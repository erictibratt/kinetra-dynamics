#include "kinetra/steering.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace kinetra {
namespace {

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

} // namespace

void SteeringOptions::validate() const {
    requireFinite(smoothing, "steering smoothing");
    requireFinite(assistLimit, "steering assist limit");
    requireFinite(gripMargin, "steering grip margin");
    requireFinite(understeerGradient, "steering understeer gradient");
    requireFinite(yawRateGain, "steering yaw rate gain");
    requireFinite(yawIntegralGain, "steering yaw integral gain");
    requireFinite(yawTrimLimit, "steering yaw trim limit");
    if (!(smoothing > 0.0)) throw std::invalid_argument("steering smoothing must be positive");
    if (!(assistLimit > 0.0)) throw std::invalid_argument("steering assist limit must be positive");
    if (!(gripMargin > 0.0 && gripMargin <= 1.0))
        throw std::invalid_argument("steering grip margin must be in (0, 1]");
    if (!(understeerGradient >= 0.0 && understeerGradient < 0.02))
        throw std::invalid_argument("steering understeer gradient out of range");
    if (!(yawRateGain >= 0.0 && yawIntegralGain >= 0.0))
        throw std::invalid_argument("steering yaw gains must be nonnegative");
    if (!(yawTrimLimit >= 0.0 && yawTrimLimit <= 0.5))
        throw std::invalid_argument("steering yaw trim limit must be in [0, 0.5]");
}

bool SteeringOverrides::empty() const {
    return !smoothing && !assistLimit && !gripMargin && !understeerGradient && !yawRateAssist
        && !yawRateGain && !yawIntegralGain && !yawTrimLimit && !raw;
}

void SteeringOverrides::applyTo(SteeringOptions& options) const {
    if (smoothing) options.smoothing = *smoothing;
    if (assistLimit) options.assistLimit = *assistLimit;
    if (gripMargin) options.gripMargin = *gripMargin;
    if (understeerGradient) options.understeerGradient = *understeerGradient;
    if (yawRateAssist) options.yawRateAssist = *yawRateAssist;
    if (yawRateGain) options.yawRateGain = *yawRateGain;
    if (yawIntegralGain) options.yawIntegralGain = *yawIntegralGain;
    if (yawTrimLimit) options.yawTrimLimit = *yawTrimLimit;
    if (raw) options.raw = *raw;
}

double lateralGripCapacity(const VehicleConfig& config, const VehicleState& state, double surfaceGrip) {
    double totalForce = 0.0;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        const double load = std::max(0.0, state.normalLoad[index]);
        if (load <= 0.0) continue;
        const double loadRatio = std::clamp(load / config.tire.loadReference, 0.05, 3.0);
        const double loadScale = std::clamp(1.0 - config.tire.loadSensitivity * (loadRatio - 1.0), 0.35, 1.35);
        totalForce += config.tire.peakFriction * surfaceGrip * loadScale * load;
    }
    return totalForce / std::max(config.sprungMass(), 1e-6);
}

SteeringController::SteeringController(SteeringOptions options) {
    configure(options);
}

void SteeringController::configure(SteeringOptions options) {
    options.validate();
    options_ = options;
    reset();
}

void SteeringController::reset() {
    yawIntegral_ = 0.0;
    smoothedSteer_ = 0.0;
    output_ = SteeringControllerOutput{};
    output_.lateralLimit = options_.assistLimit;
    output_.nominalLateralLimit = options_.assistLimit;
}

const SteeringControllerOutput& SteeringController::update(const SteeringControllerInput& input) {
    if (!(input.dt > 0.0) || !std::isfinite(input.dt)) return output_;
    const double steer = std::clamp(std::isfinite(input.steerInput) ? input.steerInput : 0.0, -1.0, 1.0);
    const double speed = std::max(0.0, std::isfinite(input.speed) ? input.speed : 0.0);
    const double vx = std::isfinite(input.vx) ? input.vx : 0.0;
    const double longitudinalAccel = std::isfinite(input.longitudinalAccel)
        ? std::abs(input.longitudinalAccel) : 0.0;
    const double yawRate = std::isfinite(input.yawRate) ? input.yawRate : 0.0;
    const double frontSlip = std::isfinite(input.frontSlipAngle)
        ? std::abs(input.frontSlipAngle) : 0.0;
    const double nominalCapacity = std::max(0.0, std::isfinite(input.nominalCapacity)
        ? input.nominalCapacity : 0.0);
    const double surfaceCapacity = std::max(0.0, std::isfinite(input.surfaceCapacity)
        ? input.surfaceCapacity : 0.0);
    const double maxSteer = std::max(1e-3, std::isfinite(input.maxSteerAngle) ? input.maxSteerAngle : 0.55);
    const double wheelbase = std::max(0.25, std::isfinite(input.wheelbase) ? input.wheelbase : 2.65);
    const double peakSlip = std::max(1e-3, std::isfinite(input.peakSlipAngle) ? input.peakSlipAngle : 0.14);

    // Both limits are fractions of the current tire capacity computed on the
    // sprung chassis mass basis. The surface capacity is used for the actual
    // lateral/yaw target so off-track/ice assist does not command a yaw rate
    // the surface cannot supply (which would wind up the integrator). Nominal
    // capacity is kept separately only for feedforward steering authority so
    // grass/run-off still permits front-wheel lock and countersteer.
    const double surfaceUse = surfaceCapacity > 1e-6
        ? std::clamp(longitudinalAccel / surfaceCapacity, 0.0, 0.92) : 0.0;
    const double nominalUse = nominalCapacity > 1e-6
        ? std::clamp(longitudinalAccel / nominalCapacity, 0.0, 0.92) : 0.0;
    const double surfaceReserve = std::sqrt(std::max(0.15, 1.0 - surfaceUse * surfaceUse));
    const double nominalReserve = std::sqrt(std::max(0.15, 1.0 - nominalUse * nominalUse));
    const double lateralLimit = std::min(options_.assistLimit,
        surfaceCapacity * options_.gripMargin * surfaceReserve);
    const double nominalLateralLimit = std::min(options_.assistLimit,
        nominalCapacity * options_.gripMargin * nominalReserve);

    double feedforward = steer;
    double assistFactor = 1.0;
    double yawRateTarget = 0.0;
    double steeringTrim = 0.0;
    double yawAssistBlend = 0.0;
    if (!options_.raw) {
        const double understeerFactor = 1.0 + options_.understeerGradient * speed * speed / wheelbase;
        double assist = std::min(1.0,
            nominalLateralLimit * understeerFactor * wheelbase
            / std::max(25.0, speed * speed) / maxSteer);
        if (!options_.yawRateAssist) {
            if (frontSlip > 0.95 * peakSlip) {
                assist *= std::clamp(
                    1.0 - (frontSlip - 0.95 * peakSlip) / (0.8 * peakSlip), 0.75, 1.0);
            }
        }
        assistFactor = std::clamp(assist, 0.0, 1.0);
        feedforward = steer * assistFactor;

        if (options_.yawRateAssist) {
            // Smooth forward-speed activation removes the old discontinuity at
            // vx = 1 m/s; reverse and parking keep feedforward lock with zero
            // yaw target/integral.
            yawAssistBlend = std::clamp((vx - 0.5) / 1.0, 0.0, 1.0);
            if (yawAssistBlend > 0.0) {
                const double kinematicYaw = vx * std::tan(maxSteer) / wheelbase;
                const double gripYaw = lateralLimit / std::max(vx, 1.0);
                yawRateTarget = yawAssistBlend * steer * std::min(kinematicYaw, gripYaw);
                const double yawError = yawRateTarget - yawRate;
                const double kp = options_.yawRateGain;
                const double ki = options_.yawIntegralGain;
                const double limit = options_.yawTrimLimit;
                if (ki > 1e-12 && limit > 0.0) {
                    const double maxIntegral = limit / ki;
                    const double candidateIntegral = std::clamp(
                        yawIntegral_ + yawError * input.dt, -maxIntegral, maxIntegral);
                    const double candidateTrim = kp * yawError + ki * candidateIntegral;
                    const double candidateSteer = feedforward + candidateTrim / maxSteer;
                    bool integrate = true;
                    // Inner trim saturation anti-windup.
                    if (std::abs(candidateTrim) > limit && candidateTrim * yawError > 0.0)
                        integrate = false;
                    // Outer command-clamp anti-windup: do not integrate further
                    // when the final steering request is already against full lock
                    // and yaw error is pushing the same way.
                    if (std::abs(candidateSteer) >= 1.0 && candidateSteer * yawError > 0.0)
                        integrate = false;
                    if (integrate) yawIntegral_ = candidateIntegral;
                } else if (limit <= 0.0) {
                    yawIntegral_ = 0.0;
                } else {
                    // ki == 0: integral state is unused.
                    yawIntegral_ = 0.0;
                }
                steeringTrim = std::clamp(kp * yawError + ki * yawIntegral_, -limit, limit);
            } else {
                yawIntegral_ = 0.0;
            }
        } else {
            yawIntegral_ = 0.0;
        }
    } else {
        yawIntegral_ = 0.0;
    }

    const double steerTarget = options_.raw
        ? steer
        : std::clamp(feedforward + steeringTrim / maxSteer, -1.0, 1.0);
    smoothedSteer_ += (steerTarget - smoothedSteer_)
        * (1.0 - std::exp(-input.dt / options_.smoothing));
    smoothedSteer_ = std::clamp(smoothedSteer_, -1.0, 1.0);

    output_.steerCommand = smoothedSteer_;
    output_.lateralLimit = lateralLimit;
    output_.nominalLateralLimit = nominalLateralLimit;
    output_.yawRateTarget = yawRateTarget;
    output_.steeringTrim = steeringTrim;
    output_.feedforward = feedforward;
    output_.assistFactor = assistFactor;
    output_.yawIntegral = yawIntegral_;
    output_.yawAssistBlend = yawAssistBlend;
    return output_;
}

} // namespace kinetra
