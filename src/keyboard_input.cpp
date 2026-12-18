#include "kinetra/keyboard_input.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinetra {
namespace {

constexpr double reverseEngageSpeedMps = 1.5; // matches DriveSession reverse gate
constexpr double twoPi = 6.283185307179586476925286766559;

bool positiveFinite(double value) {
    return std::isfinite(value) && value > 0.0;
}

double approach(double current, double target, double timeForFullScale, double dt) {
    const double maxDelta = dt / timeForFullScale;
    if (target > current) return std::min(target, current + maxDelta);
    if (target < current) return std::max(target, current - maxDelta);
    return current;
}

} // namespace

void validateKeyboardInputConfig(const KeyboardInputConfig& config) {
    if (!positiveFinite(config.steeringBuildTime)
        || !positiveFinite(config.steeringReturnTime)
        || !positiveFinite(config.steeringOppositeLockTime)
        || !positiveFinite(config.throttleRiseTime)
        || !positiveFinite(config.throttleFallTime)
        || !positiveFinite(config.brakeRiseTime)
        || !positiveFinite(config.brakeFallTime))
        throw std::invalid_argument("invalid keyboard input timing configuration");
}

KeyboardInputFilter::KeyboardInputFilter(KeyboardInputConfig config) : config_(config) {
    validateKeyboardInputConfig(config_);
}

void KeyboardInputFilter::reset() {
    state_ = KeyboardInputState{};
}

KeyboardInputState KeyboardInputFilter::update(const KeyboardInputRaw& raw, double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) return state_;

    const int direction = (raw.steerLeft ? 1 : 0) - (raw.steerRight ? 1 : 0);
    double steer = state_.steer;
    if (direction == 0) {
        steer = approach(steer, 0.0, config_.steeringReturnTime, dt);
    } else if (steer * static_cast<double>(direction) < 0.0) {
        // Opposite-lock unwind: move toward centre at the faster reversal rate,
        // then continue building toward the new direction at the normal rate.
        const double unwindTime = std::abs(steer) * config_.steeringOppositeLockTime;
        if (dt <= unwindTime) {
            steer += static_cast<double>(direction) * dt / config_.steeringOppositeLockTime;
            if (steer * static_cast<double>(direction) >= 0.0) steer = 0.0;
        } else {
            const double remaining = dt - unwindTime;
            steer = static_cast<double>(direction)
                * std::min(1.0, remaining / config_.steeringBuildTime);
        }
    } else {
        steer = approach(steer, static_cast<double>(direction),
                         config_.steeringBuildTime, dt);
    }
    state_.steer = std::clamp(steer, -1.0, 1.0);

    const double throttleTarget = raw.throttle ? 1.0 : 0.0;
    state_.throttle = approach(state_.throttle, throttleTarget,
        throttleTarget > state_.throttle ? config_.throttleRiseTime : config_.throttleFallTime, dt);

    const double brakeTarget = raw.brake ? 1.0 : 0.0;
    state_.brake = approach(state_.brake, brakeTarget,
        brakeTarget > state_.brake ? config_.brakeRiseTime : config_.brakeFallTime, dt);

    return state_;
}

std::string_view shiftGateResultId(ShiftGateResult result) {
    switch (result) {
    case ShiftGateResult::allowed: return "allowed";
    case ShiftGateResult::overRev: return "over_rev";
    case ShiftGateResult::reverseTooFast: return "reverse_too_fast";
    case ShiftGateResult::invalidGear: return "invalid_gear";
    case ShiftGateResult::noChange: return "no_change";
    }
    return "allowed";
}

ShiftGateResult evaluateKeyboardShiftGate(
    const DrivelineConfig& driveline,
    double tireRadius,
    double engineLimitRpm,
    int currentGear,
    bool shiftUp,
    double speedMps) {
    const int gearCount = driveline.gearCount();
    const double speed = std::isfinite(speedMps) ? std::max(0.0, speedMps) : 0.0;

    int candidate = 0;
    if (shiftUp) {
        candidate = currentGear == -1 ? 1 : currentGear + 1;
    } else if (currentGear == 1) {
        // Matches DriveSession: from 1st, a downshift requests reverse near
        // standstill (the transmission only takes R when throttle is also low)
        // and otherwise selects neutral.
        candidate = speed <= reverseEngageSpeedMps ? -1 : 0;
    } else {
        candidate = currentGear - 1;
    }

    if (candidate < -1 || candidate > gearCount) return ShiftGateResult::invalidGear;
    if (candidate == currentGear) return ShiftGateResult::noChange;
    if (candidate == -1 && speed > reverseEngageSpeedMps) return ShiftGateResult::reverseTooFast;

    if (!shiftUp && candidate >= 1 && positiveFinite(engineLimitRpm)
        && positiveFinite(tireRadius) && std::isfinite(speed)) {
        const double ratio = driveline.totalRatio(candidate);
        if (std::abs(ratio) > 0.0) {
            const double predicted = speed / tireRadius * std::abs(ratio) * 60.0 / twoPi;
            if (predicted > engineLimitRpm) return ShiftGateResult::overRev;
        }
    }
    return ShiftGateResult::allowed;
}

} // namespace kinetra
