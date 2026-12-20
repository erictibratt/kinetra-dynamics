#include "kinetra/drive_session.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>

namespace kinetra {
namespace {

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

double clampInput(double value) {
    return std::clamp(std::isfinite(value) ? value : 0.0, -1.0, 1.0);
}

struct GearboxProfile {
    bool automaticShift{true};
    bool manualOverride{false};
    bool manualClutchPedal{false};
    bool requireClutchForShift{false};
    bool smoothShift{false};
    double shiftTime{0.08};
    double revCutTime{0.12};
    double revMatchBlipTime{0.14};
    double overrideHoldSeconds{0.0};
};

constexpr double sportThrottleStart = 0.15;
constexpr double sportLightThrottleOptimumFraction = 0.30;
constexpr double sportLimiterSafetyFraction = 0.0125;
constexpr double sportDownshiftOptimumFraction = 0.50;
constexpr double sportKickdownOptimumFraction = 0.58;
constexpr double sportDownshiftBandTopFraction = 0.88;
constexpr double sportKickdownHysteresisFraction = 0.90;
constexpr double comfortUpshiftRpm = 6200.0;
// Comfort (sportShift=false) keeps the previous fixed 6200 RPM target and the
// original conservative limiter ceiling (5% limiter + 2500 RPM/s of shift time).
// The same ceiling is used as the fallback for custom engine configurations
// without sport-shift calibration metadata.
constexpr double comfortLimiterMarginFraction = 0.05;
constexpr double comfortShiftRiseAllowance = 2500.0; // RPM per second of shift time

bool hasSportShiftCalibration(const EngineConfig& engineConfig) {
    return engineConfig.sportWotUpshiftRpm > 0.0 && engineConfig.sportShiftRiseRpmPerSecond > 0.0;
}

double sportOptimumRpm(const EngineConfig& engineConfig) {
    return hasSportShiftCalibration(engineConfig) ? engineConfig.sportWotUpshiftRpm
                                                  : engineConfig.limitRpm;
}

constexpr GearboxProfile gearboxProfile(GearboxType type) {
    switch (type) {
    case GearboxType::dct:
        return {true, true, false, false, true, 0.035, 0.04, 0.08, 3.0};
    case GearboxType::manual:
        return {false, false, true, true, false, 0.08, 0.12, 0.14, 0.0};
    case GearboxType::sequential:
        return {false, false, true, false, false, 0.05, 0.12, 0.14, 0.0};
    case GearboxType::automatic:
    default:
        return {true, false, false, false, false, 0.08, 0.12, 0.14, 0.0};
    }
}

} // namespace

std::string_view gearboxId(GearboxType type) {
    for (const auto& preset : gearboxPresets)
        if (preset.type == type) return preset.id;
    return "automatic";
}

std::string_view gearboxLabel(GearboxType type) {
    for (const auto& preset : gearboxPresets)
        if (preset.type == type) return preset.label;
    return "AUTOMATIC";
}

bool parseGearbox(std::string_view id, GearboxType& result) {
    for (const auto& preset : gearboxPresets) {
        if (preset.id == id) {
            result = preset.type;
            return true;
        }
    }
    return false;
}

namespace {

std::string lowercaseDriveAssist(std::string_view text) {
    std::string result;
    result.reserve(text.size());
    for (const char ch : text)
        result.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    return result;
}

} // namespace

bool parseDriveAssist(std::string_view id, DriveAssist& result) {
    const std::string key = lowercaseDriveAssist(id);
    for (const auto& preset : driveAssistPresets) {
        if (preset.id == key) {
            result = preset.assist;
            return true;
        }
    }
    if (key == "traction" || key == "traction-control" || key == "tcs") {
        result = DriveAssist::tractionControl;
        return true;
    }
    if (key == "anti-lock" || key == "anti-lock-brakes" || key == "antilock") {
        result = DriveAssist::antiLockBrakes;
        return true;
    }
    if (key == "stability" || key == "stability-assist" || key == "esc") {
        result = DriveAssist::stabilityAssist;
        return true;
    }
    if (key == "steering" || key == "yaw-assist" || key == "steering-yaw" || key == "yaw") {
        result = DriveAssist::steeringYawRateAssist;
        return true;
    }
    if (key == "autohold" || key == "hold" || key == "auto_hold") {
        result = DriveAssist::autoHold;
        return true;
    }
    if (key == "idle" || key == "idle-governor" || key == "idle_governor") {
        result = DriveAssist::idleAssist;
        return true;
    }
    return false;
}

bool parseDriveAssistToggle(std::string_view text, DriveAssist& assist, bool& enabled) {
    const auto equals = text.find('=');
    if (equals == std::string_view::npos || equals == 0 || equals + 1 >= text.size()) return false;
    DriveAssist parsedAssist{};
    if (!parseDriveAssist(text.substr(0, equals), parsedAssist)) return false;
    const std::string value = lowercaseDriveAssist(text.substr(equals + 1));
    if (value == "on") enabled = true;
    else if (value == "off") enabled = false;
    else return false;
    assist = parsedAssist;
    return true;
}

bool driveAssistEnabled(const DriveAssistSettings& settings, DriveAssist assist) noexcept {
    switch (assist) {
    case DriveAssist::tractionControl: return settings.tractionControl;
    case DriveAssist::antiLockBrakes: return settings.antiLockBrakes;
    case DriveAssist::stabilityAssist: return settings.stabilityAssist;
    case DriveAssist::steeringYawRateAssist: return settings.steeringYawRateAssist;
    case DriveAssist::autoHold: return settings.autoHold;
    case DriveAssist::idleAssist: return settings.idleAssist;
    }
    return true;
}

void setDriveAssistEnabled(DriveAssistSettings& settings, DriveAssist assist, bool enabled) noexcept {
    switch (assist) {
    case DriveAssist::tractionControl: settings.tractionControl = enabled; break;
    case DriveAssist::antiLockBrakes: settings.antiLockBrakes = enabled; break;
    case DriveAssist::stabilityAssist: settings.stabilityAssist = enabled; break;
    case DriveAssist::steeringYawRateAssist: settings.steeringYawRateAssist = enabled; break;
    case DriveAssist::autoHold: settings.autoHold = enabled; break;
    case DriveAssist::idleAssist: settings.idleAssist = enabled; break;
    }
}

SteeringOptions steeringOptionsFrom(const DriveOptions& options) {
    SteeringOptions result;
    result.smoothing = options.steeringSmoothing;
    result.assistLimit = options.steeringAssistLimit;
    result.gripMargin = options.steeringGripMargin;
    result.understeerGradient = options.steeringUndersteerGradient;
    result.yawRateAssist = options.steeringYawRateAssist;
    result.yawRateGain = options.steeringYawRateGain;
    result.yawIntegralGain = options.steeringYawIntegralGain;
    result.yawTrimLimit = options.steeringYawTrimLimit;
    result.raw = options.steeringRaw;
    return result;
}

void applySteeringOptions(DriveOptions& options, const SteeringOptions& steering) {
    steering.validate();
    options.steeringSmoothing = steering.smoothing;
    options.steeringAssistLimit = steering.assistLimit;
    options.steeringGripMargin = steering.gripMargin;
    options.steeringUndersteerGradient = steering.understeerGradient;
    options.steeringYawRateAssist = steering.yawRateAssist;
    options.steeringYawRateGain = steering.yawRateGain;
    options.steeringYawIntegralGain = steering.yawIntegralGain;
    options.steeringYawTrimLimit = steering.yawTrimLimit;
    options.steeringRaw = steering.raw;
}

double sportLimiterCeilingRpm(const EngineConfig& engineConfig, GearboxType gearbox,
                              const DriveOptions&) {
    const auto profile = gearboxProfile(gearbox);
    double limiterMarginRpm{};
    if (hasSportShiftCalibration(engineConfig)) {
        // Engine-specific worst-case shift-transient rise per second of shift
        // time plus a 1.25% configured-limiter safety margin.
        limiterMarginRpm = engineConfig.limitRpm * sportLimiterSafetyFraction
                         + engineConfig.sportShiftRiseRpmPerSecond * profile.shiftTime;
    } else {
        limiterMarginRpm = engineConfig.limitRpm * comfortLimiterMarginFraction
                         + comfortShiftRiseAllowance * profile.shiftTime;
    }
    return std::max(engineConfig.idleRpm, engineConfig.limitRpm - limiterMarginRpm);
}

double sportWotUpshiftRequestRpm(const EngineConfig& engineConfig, GearboxType gearbox,
                                 const DriveOptions& options) {
    const double ceilingRpm = sportLimiterCeilingRpm(engineConfig, gearbox, options);
    const double optimumRpm = sportOptimumRpm(engineConfig);
    const double desiredRpm = options.sportUpshiftRpm > 0.0 ? options.sportUpshiftRpm : optimumRpm;
    return std::min(desiredRpm, ceilingRpm);
}

double automaticUpshiftThresholdRpm(const EngineConfig& engineConfig, GearboxType gearbox,
                                     const DriveOptions& options, double throttle) {
    const auto profile = gearboxProfile(gearbox);
    if (!options.sportShift) {
        const double limiterMarginRpm = engineConfig.limitRpm * comfortLimiterMarginFraction
                                      + comfortShiftRiseAllowance * profile.shiftTime;
        const double limiterCeilingRpm = std::max(engineConfig.idleRpm,
                                                  engineConfig.limitRpm - limiterMarginRpm);
        return std::min(comfortUpshiftRpm, limiterCeilingRpm);
    }
    const double wotRpm = sportWotUpshiftRequestRpm(engineConfig, gearbox, options);
    const double optimumRpm = sportOptimumRpm(engineConfig);
    const double minimumLightRpm = engineConfig.idleRpm * 2.0;
    const double lightRpm = std::min(wotRpm, std::clamp(
        sportLightThrottleOptimumFraction * optimumRpm, minimumLightRpm, std::max(minimumLightRpm, wotRpm)));
    const double throttleValue = std::isfinite(throttle) ? throttle : 0.0;
    const double throttleFraction = std::clamp(
        (throttleValue - sportThrottleStart) / (1.0 - sportThrottleStart), 0.0, 1.0);
    return lightRpm + (wotRpm - lightRpm) * throttleFraction;
}

double sportDownshiftThresholdRpm(const EngineConfig& engineConfig, const DriveOptions& options) {
    if (options.sportDownshiftRpm > 0.0) return options.sportDownshiftRpm;
    const double optimumRpm = sportOptimumRpm(engineConfig);
    const double lowerRpm = engineConfig.idleRpm * 1.5;
    const double upperRpm = std::max(lowerRpm, 0.85 * optimumRpm);
    return std::clamp(sportDownshiftOptimumFraction * optimumRpm, lowerRpm, upperRpm);
}

double sportKickdownThresholdRpm(const EngineConfig& engineConfig, const DriveOptions& options) {
    const double optimumRpm = sportOptimumRpm(engineConfig);
    const double lowerRpm = std::max(sportDownshiftThresholdRpm(engineConfig, options),
                                     engineConfig.idleRpm * 1.6);
    const double upperRpm = std::max(lowerRpm, 0.85 * optimumRpm);
    return std::clamp(sportKickdownOptimumFraction * optimumRpm, lowerRpm, upperRpm);
}

double sportDownshiftTargetUpperRpm(const EngineConfig& engineConfig, GearboxType gearbox,
                                    const DriveOptions& options, double throttle) {
    const double optimumRpm = sportOptimumRpm(engineConfig);
    const double ceilingRpm = sportLimiterCeilingRpm(engineConfig, gearbox, options);
    const double bandTopRpm = std::max(engineConfig.idleRpm * 1.2,
        std::min(sportDownshiftBandTopFraction * optimumRpm, ceilingRpm));
    const double throttleValue = std::isfinite(throttle) ? throttle : 0.0;
    if (throttleValue > 0.65) {
        const double hysteresisRpm = std::max(engineConfig.idleRpm * 1.2,
            sportKickdownHysteresisFraction
                * automaticUpshiftThresholdRpm(engineConfig, gearbox, options, throttleValue));
        return std::min(bandTopRpm, hysteresisRpm);
    }
    return bandTopRpm;
}

TrackConfig defaultTrackConfig() {
    TrackConfig track;
    track.width = 14.0;
    track.surfaceGrip = 1.0;
    track.offTrackGrip = 0.52;
    const double radius = 45.0;
    const double halfStraight = 70.0;
    const double y = -radius;
    constexpr double step = 4.0;
    // Bottom straight, heading +x.
    for (double x = -halfStraight; x <= halfStraight + 1e-9; x += step)
        track.centerline.push_back({x, y});
    // Right-hand 180-degree bend (counter-clockwise in world x/y).
    for (int i = 1; i < 36; ++i) {
        const double angle = -0.5 * pi + pi * i / 36.0;
        track.centerline.push_back({halfStraight + radius * std::cos(angle),
                                    radius * std::sin(angle)});
    }
    // Top straight, heading -x.
    for (double x = halfStraight - step; x >= -halfStraight - 1e-9; x -= step)
        track.centerline.push_back({x, -y});
    // Left-hand 180-degree bend back to the start point.
    for (int i = 1; i < 35; ++i) {
        const double angle = 0.5 * pi + pi * i / 36.0;
        track.centerline.push_back({-halfStraight + radius * std::cos(angle),
                                    radius * std::sin(angle)});
    }
    track.validate();
    return track;
}

DriveSession::DriveSession(EngineConfig engineConfig, DrivelineConfig drivelineConfig,
                           VehicleConfig vehicleConfig, TrackConfig trackConfig, DriveOptions options)
    : driveline_(drivelineConfig), vehicle_(vehicleConfig), track_(std::move(trackConfig)),
      lapTimer_(track_.length()), options_(options),
      steeringController_(steeringOptionsFrom(options)) {
    drivelineConfig.validate();
    vehicleConfig.validate();
    track_.config().validate();
    steeringOptionsFrom(options_).validate();
    if (!(options_.clutchEngageTime > 0 && options_.clutchReleaseTime > 0
          && options_.steeringSmoothing > 0 && options_.steeringAssistLimit > 0
          && options_.steeringGripMargin > 0 && options_.steeringGripMargin <= 1.0
          && options_.steeringUndersteerGradient >= 0 && options_.steeringUndersteerGradient < 0.02
          && options_.steeringYawRateGain >= 0 && options_.steeringYawIntegralGain >= 0
          && options_.steeringYawTrimLimit >= 0 && options_.steeringYawTrimLimit <= 0.5
          && options_.sportUpshiftRpm >= 0 && options_.sportUpshiftRpm <= 20000
          && options_.sportDownshiftRpm >= 0 && options_.sportDownshiftRpm <= 20000
          && (options_.sportUpshiftRpm == 0 || options_.sportDownshiftRpm == 0
              || options_.sportDownshiftRpm < options_.sportUpshiftRpm)
          && options_.revMatchBlipGain >= 0 && options_.revMatchBlipGain <= 0.05
          && options_.vehicleStep >= 1.0 / 30000.0 && options_.vehicleStep <= 0.005
          && std::isfinite(options_.seededBestLap) && options_.seededBestLap >= 0.0))
        throw std::invalid_argument("invalid drive options");
    DriveAssistSettings initialAssists;
    initialAssists.tractionControl = options_.tractionControl;
    initialAssists.antiLockBrakes = options_.antiLockBrakes;
    initialAssists.stabilityAssist = options_.stabilityAssist;
    initialAssists.steeringYawRateAssist = options_.steeringYawRateAssist;
    initialAssists.autoHold = options_.autoHold;
    initialAssists.idleAssist = options_.idleAssist;
    setAssists(initialAssists);
    engine_ = std::make_unique<Engine>(std::move(engineConfig));
    if (options_.threads > 0) engine_->setThreadCount(options_.threads);
    if (options_.cuda) engine_->setCuda(true);
    engine_->enableProfiling(options_.engineProfiling);
    reset();
}

void DriveSession::setAssistEnabled(DriveAssist assist, bool enabled) noexcept {
    const auto index = static_cast<std::size_t>(assist);
    if (index < assist_.size()) assist_[index].store(enabled, std::memory_order_release);
}

bool DriveSession::assistEnabled(DriveAssist assist) const noexcept {
    const auto index = static_cast<std::size_t>(assist);
    return index < assist_.size() ? assist_[index].load(std::memory_order_acquire) : true;
}

void DriveSession::setAssists(const DriveAssistSettings& settings) noexcept {
    for (std::size_t i = 0; i < driveAssistPresets.size(); ++i)
        assist_[i].store(driveAssistEnabled(settings, driveAssistPresets[i].assist),
                         std::memory_order_release);
}

DriveAssistSettings DriveSession::assists() const noexcept {
    DriveAssistSettings settings;
    for (std::size_t i = 0; i < driveAssistPresets.size(); ++i)
        setDriveAssistEnabled(settings, driveAssistPresets[i].assist,
                              assist_[i].load(std::memory_order_acquire));
    return settings;
}

void DriveSession::reset() {
    const auto start = track_.sample(0.0);
    const auto startSurface = track_.surface(start.x, start.y);
    VehicleState initial;
    initial.x = start.x;
    initial.y = start.y;
    initial.z = startSurface.height + vehicle_.config().cgHeight;
    initial.yaw = std::atan2(start.tangentY, start.tangentX);
    projection_ = track_.project(initial.x, initial.y);
    surfaceHintSegment_ = projection_.segment;
    surfaceGrip_ = startSurface.grip;
    surfaceHeight_ = startSurface.height;
    surfaceSlopeX_ = -startSurface.normalX / startSurface.normalZ;
    surfaceSlopeY_ = -startSurface.normalY / startSurface.normalZ;
    surfaceRefX_ = initial.x;
    surfaceRefY_ = initial.y;
    vehicle_.reset(initial);
    lapTimer_.reset();
    lapTimer_.seedBestLap(options_.seededBestLap);
    lapTimer_.update(engine_->state().time, projection_.s, true);
    gear_ = 1;
    targetGear_ = 1;
    shiftTimer_ = 0;
    revCutTimer_ = 0;
    clutch_ = 0;
    dctManualHold_ = 0;
    steeringController_.reset();
    steeringState_ = 0;
    steeringTrim_ = 0;
    yawRateTarget_ = 0;
    throttleDemand_ = brakeDemand_ = steerDemand_ = 0;
    engineThrottleCommand_ = 0;
    lateralLimit_ = options_.steeringAssistLimit;
    revMatchTargetRpm_ = 0;
    revMatchBlipTimer_ = 0;
    revMatchBlipping_ = false;
    reverseRequested_ = false;
    vehicleAccumulator_ = 0;
    accumulatedWheelDriveTorque_ = {};
    accumulatedReflectedInertia_ = {};
    previousEngineStep_ = 1e-5;
    trackTimer_ = 0;
    lastLapTime_ = 0;
    stallTimer_ = 0;
    starting_ = engine_->state().rpm() < 600;
    wrongWay_ = false;
    barrierContact_ = false;
    revMatchCut_ = false;
    autoHolding_ = false;
    stabilityActive_ = false;
    drivelineOutput_ = {};
    drivelineWheels_ = {};
}

void DriveSession::updateTrack() {
    projection_ = track_.project(vehicle_.state().x, vehicle_.state().y);
    barrierContact_ = false;
    if (track_.beyondBarrier(projection_.lateral)) {
        const double sign = projection_.lateral >= 0 ? 1.0 : -1.0;
        // Inward normal: -sign * left(tangent) = sign * (tangentY, -tangentX).
        const double inwardX = sign * projection_.tangentY;
        const double inwardY = -sign * projection_.tangentX;
        const double penetration = projection_.distance - track_.barrierLimit();
        vehicle_.applyBarrierImpulse(inwardX, inwardY, penetration + 0.02);
        projection_ = track_.project(vehicle_.state().x, vehicle_.state().y);
        barrierContact_ = true;
    }
    surfaceHintSegment_ = projection_.segment;
    const auto surface = track_.surface(projection_, vehicle_.state().x, vehicle_.state().y);
    surfaceGrip_ = surface.grip;
    surfaceHeight_ = surface.height;
    surfaceSlopeX_ = -surface.normalX / surface.normalZ;
    surfaceSlopeY_ = -surface.normalY / surface.normalZ;
    surfaceRefX_ = vehicle_.state().x;
    surfaceRefY_ = vehicle_.state().y;
    const bool valid = projection_.distance <= track_.width();
    const auto update = lapTimer_.update(engine_->state().time, projection_.s, valid);
    if (update.lapCompleted) lastLapTime_ = update.lapTime;
    wrongWay_ = update.wrongWay;
}

void DriveSession::updateTransmission(const DriverInput& input, bool shiftUp, bool shiftDown, double dt,
                                      const ShiftThresholds& thresholds) {
    const double speed = vehicle_.state().speed();
    const double rpm = engine_->state().rpm();
    const double idle = engine_->config().idleRpm;
    const double radius = vehicle_.config().tire.radius;
    auto predictedEngineRpm = [&](double vehicleSpeed, int gear) {
        const double ratio = std::abs(driveline_.config().totalRatio(gear));
        return ratio > 0 ? vehicleSpeed / radius * ratio * 60.0 / (2.0 * pi) : 0.0;
    };
    const auto gearbox = gearboxProfile(options_.gearbox);
    if (dctManualHold_ > 0) dctManualHold_ = std::max(0.0, dctManualHold_ - dt);
    if (revMatchBlipTimer_ > 0) revMatchBlipTimer_ = std::max(0.0, revMatchBlipTimer_ - dt);
    if (shiftTimer_ > 0) {
        shiftTimer_ -= dt;
        if (shiftTimer_ <= 0) {
            const bool downshift = targetGear_ < gear_;
            gear_ = targetGear_;
            shiftTimer_ = 0;
            if (downshift && gear_ >= 1) {
                revMatchCut_ = false;
                revMatchBlipTimer_ = gearbox.revMatchBlipTime;
                revCutTimer_ = 0;
                revMatchTargetRpm_ = predictedEngineRpm(speed, gear_);
            } else if (downshift && gear_ <= 0) {
                revMatchCut_ = false;
                revMatchBlipTimer_ = 0;
                revCutTimer_ = 0;
            } else {
                revMatchCut_ = true;
                revCutTimer_ = gearbox.revCutTime;
                revMatchBlipTimer_ = 0;
            }
        }
    } else {
        const double clutchPedal = std::clamp(std::isfinite(input.clutch) ? input.clutch : 0.0, 0.0, 1.0);
        const bool clutchPedalPressed = gearbox.manualClutchPedal && clutchPedal < 0.5;
        auto request = [&](int candidate, bool requireClutch = false) -> bool {
            if (requireClutch && gearbox.requireClutchForShift && !clutchPedalPressed) return false;
            if (candidate < -1 || candidate > driveline_.config().gearCount()) return false;
            if (candidate == -1 && speed > 1.5) return false;
            if (candidate == gear_) return false;
            targetGear_ = candidate;
            shiftTimer_ = gearbox.shiftTime;
            revMatchCut_ = false;
            revCutTimer_ = 0;
            revMatchBlipTimer_ = 0;
            revMatchBlipping_ = candidate >= 1 && candidate < gear_;
            revMatchTargetRpm_ = revMatchBlipping_ ? predictedEngineRpm(speed, candidate) : 0.0;
            return true;
        };
        auto downshiftCandidate = [&](double upperRpm) {
            int best = 0;
            for (int candidate = gear_ - 1; candidate >= 1; --candidate) {
                const double candidateRpm = predictedEngineRpm(speed, candidate);
                if (candidateRpm <= upperRpm) best = candidate;
                else break;
            }
            return best;
        };
        const bool manualRequestAllowed = !gearbox.automaticShift || gearbox.manualOverride;
        if (reverseRequested_) {
            if (speed <= 1.5) request(-1);
            reverseRequested_ = false;
        } else if (shiftUp && manualRequestAllowed) {
            if (request(gear_ == -1 ? 1 : gear_ + 1, true) && gearbox.manualOverride)
                dctManualHold_ = gearbox.overrideHoldSeconds;
        } else if (shiftDown && manualRequestAllowed) {
            const bool shifted = gear_ == 1 && speed <= 1.5 && throttleDemand_ < 0.05
                ? request(-1, true) : request(gear_ - 1, true);
            if (shifted && gearbox.manualOverride) dctManualHold_ = gearbox.overrideHoldSeconds;
        } else if (gearbox.automaticShift && dctManualHold_ <= 0.0 && gear_ >= 1
                   && !revMatchCut_ && revMatchBlipTimer_ <= 0.0) {
            const double predicted = predictedEngineRpm(speed, gear_);
            const bool locked = speed > 2.0 && clutch_ > 0.99 && drivelineOutput_.locked
                && std::abs(drivelineOutput_.slip) < 2.0;
            const double upshiftRpm = thresholds.upshift;
            const double brakeDownshiftRpm = thresholds.brakeDownshift;
            const double kickdownRpm = thresholds.kickdown;
            const double downshiftTargetUpper = thresholds.downshiftUpper;
            const double upshiftActiveThrottle = options_.sportShift ? 0.05 : 0.15;
            if (locked) {
                if (input.throttle > upshiftActiveThrottle && rpm > upshiftRpm
                    && gear_ < driveline_.config().gearCount())
                    request(gear_ + 1);
                else if (gear_ > 1 && input.brake > 0.05 && rpm < brakeDownshiftRpm) {
                    const int target = options_.sportShift
                        ? downshiftCandidate(downshiftTargetUpper) : gear_ - 1;
                    if (target > 0) request(target);
                } else if (options_.sportShift && gear_ > 1 && input.throttle > 0.65 && rpm < kickdownRpm) {
                    const int target = downshiftCandidate(downshiftTargetUpper);
                    if (target > 0) request(target);
                } else if (rpm < 1100 && gear_ > 1) {
                    request(gear_ - 1);
                } else if (gear_ > 1) {
                    const double ratio = std::abs(driveline_.config().totalRatio(gear_));
                    const double minimumSpeed = 230.0 * radius / ratio;
                    if (speed < minimumSpeed * 0.95) request(gear_ - 1);
                }
            } else if (gear_ > 1 && input.brake > 0.05) {
                const double trigger = options_.sportShift ? brakeDownshiftRpm : idle * 1.7;
                if (predicted < trigger) {
                    const int target = options_.sportShift
                        ? downshiftCandidate(downshiftTargetUpper) : gear_ - 1;
                    if (target > 0) request(target);
                }
            } else if (gear_ > 1 && predicted < idle * 1.05) {
                request(gear_ - 1);
            }
        }
    }
    if (revMatchCut_ && gear_ >= 1) {
        revCutTimer_ -= dt;
        const double expectedRpm = predictedEngineRpm(speed, gear_);
        if (shiftTimer_ > 0 || revCutTimer_ <= 0 || throttleDemand_ <= 0.05
            || clutch_ > 0.95 || std::abs(rpm - expectedRpm) < 450.0)
            revMatchCut_ = false;
    }
    const bool blipping = (shiftTimer_ > 0 && targetGear_ >= 1 && targetGear_ < gear_)
        || (revMatchBlipTimer_ > 0 && gear_ >= 1);
    if (blipping)
        revMatchTargetRpm_ = predictedEngineRpm(speed, shiftTimer_ > 0 ? targetGear_ : gear_);
    revMatchBlipping_ = blipping;

    double desired = 0;
    bool declutching = false;
    const double clutchPedal = std::clamp(std::isfinite(input.clutch) ? input.clutch : 0.0, 0.0, 1.0);
    auto assistClutch = [&]() -> double {
        const double predicted = predictedEngineRpm(speed, gear_);
        const bool coasting = throttleDemand_ < 0.05;
        const bool braking = input.brake > 0.03 || input.handbrake > 0.03;
        // Declutch before the wheels drag the engine down near stall. Under
        // braking without throttle this happens around 1.8x idle with a fast
        // release, keeping the engine out of the 600-800 RPM rough idle band.
        const double disengageRpm = idle * (braking ? 1.8 : 1.15);
        declutching = coasting && gear_ >= 1 && predicted < disengageRpm;
        if (declutching) return 0.0;
        if (speed < 1.5 || predicted < idle * 1.1) {
            double result = std::clamp(engineThrottleCommand_ * 1.4, 0.0, 1.0);
            if (input.brake > 0.15) result = 0.0;
            return result;
        }
        return 1.0;
    };
    if (shiftTimer_ > 0 || gear_ == 0) {
        desired = 0;
    } else if (gearbox.manualClutchPedal && clutchPedal < 0.5) {
        desired = 0;
    } else if (starting_ || rpm < 250) {
        desired = 0;
    } else {
        desired = assistClutch();
    }
    if (rpm < idle * 0.75 && !starting_)
        desired = std::min(desired, std::clamp((rpm - idle * 0.45) / (idle * 0.3), 0.0, 1.0));
    desired = std::clamp(desired, 0.0, 1.0);
    const double releaseTime = declutching
        ? std::min(options_.clutchReleaseTime, 0.02)
        : options_.clutchReleaseTime;
    const double rate = desired > clutch_
        ? dt / options_.clutchEngageTime
        : dt / releaseTime;
    clutch_ += std::clamp(desired - clutch_, -rate, rate);
    clutch_ = std::clamp(clutch_, 0.0, 1.0);
}

double DriveSession::advance(const DriverInput& input, double maxSimulationTime,
                             const std::function<void(const EngineState&)>& onEngineState) {
    if (!(maxSimulationTime >= 0) || !std::isfinite(maxSimulationTime))
        throw std::invalid_argument("simulation time must be finite and nonnegative");
    if (input.reset) reset();
    if (input.reverse) reverseRequested_ = true;
    throttleDemand_ = std::clamp(std::isfinite(input.throttle) ? input.throttle : 0.0, 0.0, 1.0);
    brakeDemand_ = std::clamp(std::isfinite(input.brake) ? input.brake : 0.0, 0.0, 1.0);
    steerDemand_ = clampInput(input.steer);
    bool shiftUp = input.shiftUp;
    bool shiftDown = input.shiftDown;
    double advanced = 0;
    const double engineInertia = engine_->config().inertia + engine_->config().flywheel;
    const auto gearbox = gearboxProfile(options_.gearbox);
    ShiftThresholds thresholds;
    if (gearbox.automaticShift) {
        const auto& config = engine_->config();
        thresholds.upshift = automaticUpshiftThresholdRpm(config, options_.gearbox, options_, input.throttle);
        thresholds.brakeDownshift = options_.sportShift ? sportDownshiftThresholdRpm(config, options_) : 1850.0;
        thresholds.kickdown = options_.sportShift ? sportKickdownThresholdRpm(config, options_) : 3500.0;
        thresholds.downshiftUpper = options_.sportShift
            ? sportDownshiftTargetUpperRpm(config, options_.gearbox, options_, input.throttle) : 6200.0;
    }
    double nominalGripCapacity = 0.0, surfaceGripCapacity = 0.0;
    bool gripCapacityDirty = true;

    while (advanced < maxSimulationTime - 1e-12) {
        const auto& state = engine_->state();
        const double rpm = state.rpm();
        // Snapshot the live toggles once per substep so every branch in this
        // step sees a consistent assist configuration.
        const bool tractionControl = assistEnabled(DriveAssist::tractionControl);
        const bool antiLockBrakes = assistEnabled(DriveAssist::antiLockBrakes);
        const bool stabilityAssist = assistEnabled(DriveAssist::stabilityAssist);
        const bool steeringYawRateAssist = assistEnabled(DriveAssist::steeringYawRateAssist);
        const bool autoHold = assistEnabled(DriveAssist::autoHold);
        const bool idleAssist = assistEnabled(DriveAssist::idleAssist);

        if (!starting_ && engine_->state().rpm() < 120) {
            starting_ = true;
            clutch_ = 0;
        }
        if (starting_ && rpm > 650) starting_ = false;

        const double stepEstimate = std::clamp(previousEngineStep_, 1e-6, 1.0 / 30000.0);
        const double netEngineTorque = state.shaftTorque + state.starterTorque - state.brakeTorque;
        const auto loads = vehicle_.wheelLoads();
        std::array<double, 4> wheelOmega{}, wheelInertia{}, wheelLoad{};
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            wheelOmega[index] = loads[index].omega;
            wheelInertia[index] = loads[index].inertia;
            wheelLoad[index] = loads[index].externalTorque;
        }
        DriveInput driveInput;
        driveInput.clutch = clutch_;
        driveInput.gear = gear_;
        driveInput.brake = 0;
        drivelineWheels_ = driveline_.coupleWheels(state.omega, netEngineTorque, engineInertia,
                                                   wheelOmega, wheelInertia, wheelLoad,
                                                   driveInput, stepEstimate);
        drivelineOutput_ = drivelineWheels_.aggregate;

        Control control;
        control.throttle = throttleDemand_;
        if (shiftTimer_ > 0 || revMatchCut_)
            control.throttle = gearbox.smoothShift ? throttleDemand_ * 0.55 : 0.0;
        if (revMatchBlipping_ && input.ignition) {
            const double blip = std::clamp((revMatchTargetRpm_ - rpm) * options_.revMatchBlipGain, 0.0, 0.85);
            control.throttle = std::max(control.throttle, blip);
        }
        if (tractionControl && gear_ > 0) {
            double spin = 0.0;
            int count = 0;
            const auto layout = driveline_.config().layout;
            for (int i = 0; i < 4; ++i) {
                const bool driven = layout == DriveLayout::allWheelDrive
                    || (layout == DriveLayout::frontWheelDrive && i < 2)
                    || (layout == DriveLayout::rearWheelDrive && i >= 2);
                if (!driven) continue;
                spin += vehicle_.state().slipRatio[static_cast<std::size_t>(i)];
                ++count;
            }
            spin = count > 0 ? spin / count : 0.0;
            if (spin > 0.18)
                control.throttle *= std::clamp(1.0 - (spin - 0.18) * 2.5, 0.25, 1.0);
        }
        engineThrottleCommand_ = control.throttle;
        control.idleGovernor = idleAssist;
        control.brake = 0;
        control.ignition = input.ignition;
        control.starter = starting_ && input.ignition;
        control.drivelineTorque = drivelineOutput_.crankTorque;
        const double remaining = maxSimulationTime - advanced;
        const double dt = engine_->step(control, std::min(remaining, 1.0 / 30000.0));
        previousEngineStep_ = dt;
        if (onEngineState) onEngineState(engine_->state());

        const double updatedSpeed = vehicle_.state().speed();
        const auto& vehicleState = vehicle_.state();
        // Normal loads change at vehicle steps and the track surface update.
        // Between those events the steering input uses the exact same capacity.
        if (gripCapacityDirty) {
            nominalGripCapacity = lateralGripCapacity(vehicle_.config(), vehicleState, 1.0);
            surfaceGripCapacity = lateralGripCapacity(vehicle_.config(), vehicleState, surfaceGrip_);
            gripCapacityDirty = false;
        }
        SteeringControllerInput steeringInput;
        steeringInput.dt = dt;
        steeringInput.steerInput = steerDemand_;
        steeringInput.speed = updatedSpeed;
        steeringInput.vx = vehicleState.vx;
        steeringInput.longitudinalAccel = vehicleState.ax;
        steeringInput.yawRate = vehicleState.yawRate;
        steeringInput.frontSlipAngle = std::max(std::abs(vehicleState.slipAngle[frontLeft]),
                                                std::abs(vehicleState.slipAngle[frontRight]));
        steeringInput.nominalCapacity = nominalGripCapacity;
        steeringInput.surfaceCapacity = surfaceGripCapacity;
        steeringInput.maxSteerAngle = vehicle_.config().maxSteerAngle;
        steeringInput.wheelbase = vehicle_.config().wheelbase();
        steeringInput.peakSlipAngle = vehicle_.config().tire.peakSlipAngle;
        steeringController_.setYawRateAssist(steeringYawRateAssist);
        const auto& steering = steeringController_.update(steeringInput);
        lateralLimit_ = steering.lateralLimit;
        yawRateTarget_ = steering.yawRateTarget;
        steeringTrim_ = steering.steeringTrim;
        steeringState_ = steering.steerCommand;

        autoHolding_ = autoHold && throttleDemand_ < 0.04 && updatedSpeed < 0.45;
        double brake = std::clamp(std::isfinite(input.brake) ? input.brake : 0.0, 0.0, 1.0);
        if (antiLockBrakes && brake > 0 && updatedSpeed > 2.0) {
            double minimumSlip = 0;
            for (double slip : vehicle_.state().slipRatio) minimumSlip = std::min(minimumSlip, slip);
            if (minimumSlip < -0.10)
                brake *= std::clamp(1.0 - (-minimumSlip - 0.10) * 6.0, 0.05, 1.0);
        }
        if (autoHolding_) brake = 1.0;
        const double handbrake = std::clamp(std::isfinite(input.handbrake) ? input.handbrake : 0.0, 0.0, 1.0);

        std::array<double, 4> escBrakeTorque{};
        stabilityActive_ = false;
        if (stabilityAssist && !autoHolding_ && vehicle_.state().vx > 4.0) {
            const double escVx = vehicle_.state().vx;
            double desiredYawRate{};
            if (!options_.steeringRaw && steeringYawRateAssist && vehicle_.state().vx > 0.5) {
                desiredYawRate = yawRateTarget_;
            } else {
                const double effectiveWheelbase = vehicle_.config().wheelbase()
                    + options_.steeringUndersteerGradient * escVx * escVx;
                const double steerAngle = std::clamp(steeringState_ * vehicle_.config().maxSteerAngle, -1.25, 1.25);
                desiredYawRate = escVx * std::tan(steerAngle) / std::max(effectiveWheelbase, 0.5);
                const double maxYawRate = surfaceGripCapacity * options_.steeringGripMargin / std::max(escVx, 2.0);
                desiredYawRate = std::clamp(desiredYawRate, -maxYawRate, maxYawRate);
            }
            const double yawError = desiredYawRate - vehicle_.state().yawRate;
            if (std::abs(yawError) > 0.14) {
                const double magnitude = std::clamp((std::abs(yawError) - 0.14) / 1.0, 0.0, 1.0);
                const double torque = 3500.0 * magnitude;
                // Braking the left wheels adds positive (left) yaw moment and
                // braking the right wheels adds negative (right) yaw moment.
                // Keep most of the braking on the rear inner wheel so the
                // front tires retain lateral grip.
                if (yawError > 0.0) {
                    escBrakeTorque[frontLeft] = 0.15 * torque;
                    escBrakeTorque[rearLeft] = 0.85 * torque;
                } else {
                    escBrakeTorque[frontRight] = 0.15 * torque;
                    escBrakeTorque[rearRight] = 0.85 * torque;
                }
                stabilityActive_ = torque > 1.0;
            }
        }

        VehicleInput vehicleInput;
        vehicleInput.steer = steeringState_;
        vehicleInput.brake = brake;
        vehicleInput.handbrake = handbrake;
        vehicleInput.surfaceGrip = surfaceGrip_;
        vehicleInput.surfaceHeight = surfaceHeight_
            + surfaceSlopeX_ * (vehicle_.state().x - surfaceRefX_)
            + surfaceSlopeY_ * (vehicle_.state().y - surfaceRefY_);
        vehicleInput.surfaceSlopeX = surfaceSlopeX_;
        vehicleInput.surfaceSlopeY = surfaceSlopeY_;
        vehicleInput.escBrakeTorque = escBrakeTorque;
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            accumulatedWheelDriveTorque_[index] += drivelineWheels_.wheelTorque[index] * dt;
            accumulatedReflectedInertia_[index] += drivelineWheels_.reflectedInertia[index] * dt;
        }
        vehicleAccumulator_ += dt;
        if (vehicleAccumulator_ + 1e-12 >= options_.vehicleStep) {
            // Continuous track surface update at the vehicle physics substep
            // (rather than a 20 ms control tick): height, normal/slopes and
            // grip stay consistent across longitudinal grade and banking and
            // remove the vertical step kicks at speed on GP elevation.
            const auto& vehiclePosition = vehicle_.state();
            projection_ = track_.projectNear(vehiclePosition.x, vehiclePosition.y,
                                             surfaceHintSegment_, surfaceHintSegment_);
            const auto surface = track_.surface(projection_, vehiclePosition.x, vehiclePosition.y);
            surfaceGrip_ = surface.grip;
            surfaceHeight_ = surface.height;
            surfaceSlopeX_ = -surface.normalX / surface.normalZ;
            surfaceSlopeY_ = -surface.normalY / surface.normalZ;
            surfaceRefX_ = vehiclePosition.x;
            surfaceRefY_ = vehiclePosition.y;
            vehicleInput.surfaceGrip = surfaceGrip_;
            vehicleInput.surfaceHeight = surfaceHeight_;
            vehicleInput.surfaceSlopeX = surfaceSlopeX_;
            vehicleInput.surfaceSlopeY = surfaceSlopeY_;
            std::array<double, 4> meanDrive{}, meanInertia{};
            for (int i = 0; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                meanDrive[index] = accumulatedWheelDriveTorque_[index] / vehicleAccumulator_;
                meanInertia[index] = accumulatedReflectedInertia_[index] / vehicleAccumulator_;
            }
            vehicle_.step(vehicleAccumulator_, vehicleInput, meanDrive, meanInertia);
            gripCapacityDirty = true;
            vehicleAccumulator_ = 0;
            accumulatedWheelDriveTorque_ = {};
            accumulatedReflectedInertia_ = {};
        }
        if (autoHolding_) vehicle_.applyStandstillHold(0.55);

        trackTimer_ += dt;
        if (trackTimer_ >= 0.02) {
            trackTimer_ = 0;
            updateTrack();
            gripCapacityDirty = true;
        }
        updateTransmission(input, shiftUp, shiftDown, dt, thresholds);
        shiftUp = shiftDown = false;
        advanced += dt;
    }
    return advanced;
}

DriveTelemetry DriveSession::telemetry() const {
    const auto& vehicle = vehicle_.state();
    const auto& engine = engine_->state();
    DriveTelemetry result;
    result.time = engine.time;
    result.speed = vehicle.speed();
    result.speedKmh = result.speed * 3.6;
    result.rpm = engine.rpm();
    result.throttle = throttleDemand_;
    result.brake = brakeDemand_;
    result.steer = steerDemand_;
    result.clutch = clutch_;
    result.lateral = projection_.lateral;
    result.trackDistance = projection_.distance;
    result.z = vehicle.z;
    result.roll = vehicle.roll;
    result.pitch = vehicle.pitch;
    result.steeringAngle = vehicle.steerAngle;
    result.lateralAcceleration = vehicle.ay;
    result.frontSlipAngle = std::max(std::abs(vehicle.slipAngle[frontLeft]),
                                     std::abs(vehicle.slipAngle[frontRight]));
    result.lateralLimit = lateralLimit_;
    result.yawRateTarget = yawRateTarget_;
    result.steeringTrim = steeringTrim_;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        result.wheelSlipRatio[index] = vehicle.slipRatio[index];
        result.wheelSteerAngle[index] = vehicle.wheelSteerAngle[index];
        result.normalLoad[index] = vehicle.normalLoad[index];
        result.suspensionCompression[index] = vehicle.suspensionCompression[index];
        result.wheelOmega[index] = vehicle.wheelOmega[index];
        result.wheelLongitudinalForce[index] = vehicle.longitudinalForce[index];
        result.wheelLateralForce[index] = vehicle.lateralForce[index];
        result.wheelDriveTorque[index] = drivelineWheels_.wheelTorque[index];
    }
    result.gear = gear_;
    result.targetGear = targetGear_;
    result.shifting = shiftTimer_ > 0;
    result.offTrack = !track_.onTrack(projection_.lateral);
    result.wrongWay = wrongWay_;
    result.barrierContact = barrierContact_;
    result.engineRunning = engine.rpm() > 300;
    result.stalled = !starting_ && engine.rpm() < 120 && vehicle.speed() < 0.5;
    result.autoHolding = autoHolding_;
    result.stabilityActive = stabilityActive_;
    const DriveAssistSettings activeAssists = assists();
    result.assistTractionControl = activeAssists.tractionControl;
    result.assistAntiLockBrakes = activeAssists.antiLockBrakes;
    result.assistStability = activeAssists.stabilityAssist;
    result.assistSteeringYawRate = activeAssists.steeringYawRateAssist;
    result.assistAutoHold = activeAssists.autoHold;
    result.assistIdle = activeAssists.idleAssist;
    result.lapTime = lapTimer_.currentLapTime();
    result.bestLapTime = lapTimer_.bestLapTime();
    result.lastLapTime = lastLapTime_;
    result.laps = lapTimer_.lapCount();
    return result;
}

DriverInput autopilotInput(const DriveSession& session) {
    DriverInput input;
    const auto& state = session.vehicleState();
    const auto& track = session.track();
    const double speed = state.speed();
    const double lookahead = std::clamp(6.0 + 0.35 * speed, 6.0, 24.0);
    const auto target = track.sample(session.projection().s + lookahead);
    const double dx = target.x - state.x;
    const double dy = target.y - state.y;
    const double cosine = std::cos(state.yaw);
    const double sine = std::sin(state.yaw);
    const double left = -sine * dx + cosine * dy;
    // Pure-pursuit curvature -> desired lateral acceleration. The steering
    // assist maps a full steering request onto its current lateral target, so
    // the normalized request is desired lateral acceleration / limit.
    const double distanceSquared = std::max(1.0, dx * dx + dy * dy);
    const double curvature = 2.0 * left / distanceSquared;
    const double desiredLateralAcceleration = speed * speed * curvature;
    if (session.options().steeringRaw) {
        // Raw autopilot: invert the bicycle mapping onto the direct steering
        // range instead of using the assisted lateral-limit normalization.
        const double effectiveWheelbase = session.vehicle().config().wheelbase()
            + session.options().steeringUndersteerGradient * speed * speed;
        const double desiredSteer = speed > 0.5
            ? std::atan(desiredLateralAcceleration * effectiveWheelbase / (speed * speed))
            : 0.0;
        input.steer = std::clamp(desiredSteer / session.vehicle().config().maxSteerAngle, -1.0, 1.0);
    } else {
        const double lateralLimit = std::max(1.0, session.steeringLateralLimit());
        input.steer = std::clamp(desiredLateralAcceleration / lateralLimit, -1.0, 1.0);
    }

    double targetSpeed = 34.0;
    for (double distance : {0.0, 10.0, 20.0, 35.0, 55.0, 80.0}) {
        const double at = session.projection().s + distance;
        const auto before = track.sample(at - 6.0);
        const auto after = track.sample(at + 6.0);
        const double cross = std::abs(before.tangentX * after.tangentY - before.tangentY * after.tangentX);
        const double dot = before.tangentX * after.tangentX + before.tangentY * after.tangentY;
        const double pathCurvature = std::atan2(cross, dot) / 12.0;
        const double cornerSpeed = pathCurvature > 1e-5
            ? std::min(34.0, std::sqrt(9.2 / pathCurvature))
            : 34.0;
        const double allowed = std::sqrt(cornerSpeed * cornerSpeed + 2.0 * 6.0 * distance);
        targetSpeed = std::min(targetSpeed, allowed);
    }
    targetSpeed = std::clamp(targetSpeed, 9.0, 34.0);
    if (speed < targetSpeed - 0.5) input.throttle = 0.85;
    else if (speed < targetSpeed) input.throttle = 0.35;
    if (speed > targetSpeed + 1.5) input.brake = std::min(1.0, (speed - targetSpeed) / 6.0);
    else if (speed > targetSpeed + 0.3) input.brake = 0.15;
    return input;
}

} // namespace kinetra
