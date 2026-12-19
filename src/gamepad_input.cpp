#include "kinetra/gamepad_input.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinetra {
namespace {

double normalizedAxis(std::int16_t value) {
    return std::clamp(static_cast<double>(value) / 32767.0, -1.0, 1.0);
}

double normalizedTrigger(std::uint8_t value, double deadzone) {
    const double raw = std::clamp(static_cast<double>(value) / 255.0, 0.0, 1.0);
    if (!(deadzone > 0.0)) return raw;
    if (raw <= deadzone) return 0.0;
    return std::clamp((raw - deadzone) / (1.0 - deadzone), 0.0, 1.0);
}

} // namespace

void validateGamepadDeadzoneConfig(const GamepadDeadzoneConfig& config) {
    if (!std::isfinite(config.leftStickRadial) || config.leftStickRadial < 0.0
        || config.leftStickRadial >= 1.0)
        throw std::invalid_argument("gamepad stick deadzone must be in [0, 1)");
    if (!std::isfinite(config.trigger) || config.trigger < 0.0 || config.trigger >= 1.0)
        throw std::invalid_argument("gamepad trigger deadzone must be in [0, 1)");
}

GamepadMapping mapGamepadState(const GamepadRawState& raw, const GamepadDeadzoneConfig& deadzone) {
    validateGamepadDeadzoneConfig(deadzone);
    const double nx = normalizedAxis(raw.thumbLeftX);
    const double ny = normalizedAxis(raw.thumbLeftY);
    const double magnitude = std::hypot(nx, ny);
    double mappedX = 0.0;
    double mappedY = 0.0;
    if (magnitude > deadzone.leftStickRadial && magnitude > 1e-12) {
        const double scaled = std::min(1.0,
            (magnitude - deadzone.leftStickRadial) / (1.0 - deadzone.leftStickRadial));
        mappedX = nx / magnitude * scaled;
        mappedY = ny / magnitude * scaled;
    }
    const double left = normalizedTrigger(raw.leftTrigger, deadzone.trigger);
    const double right = normalizedTrigger(raw.rightTrigger, deadzone.trigger);

    GamepadMapping result;
    result.steer = -mappedX; // XInput positive X is right; Kinetra steer positive is left.
    result.throttle = std::clamp(std::max(right, std::max(0.0, mappedY)), 0.0, 1.0);
    result.brake = std::clamp(std::max(left, std::max(0.0, -mappedY)), 0.0, 1.0);
    result.clutch = (raw.buttons & xinputButton::leftShoulder) != 0;
    result.handbrake = (raw.buttons & xinputButton::a) != 0;
    result.shiftUp = (raw.buttons & xinputButton::x) != 0;
    result.shiftDown = (raw.buttons & xinputButton::b) != 0;
    result.reset = (raw.buttons & xinputButton::y) != 0;
    result.reverse = (raw.buttons & xinputButton::dpadDown) != 0;
    return result;
}

void GamepadEdgeTracker::reset() {
    shiftUp_ = shiftDown_ = reset_ = reverse_ = false;
}

void GamepadEdgeTracker::synchronize(const GamepadMapping& mapping) {
    shiftUp_ = mapping.shiftUp;
    shiftDown_ = mapping.shiftDown;
    reset_ = mapping.reset;
    reverse_ = mapping.reverse;
}

GamepadButtonEvents GamepadEdgeTracker::update(const GamepadMapping& mapping) {
    GamepadButtonEvents events;
    events.shiftUp = mapping.shiftUp && !shiftUp_;
    events.shiftDown = mapping.shiftDown && !shiftDown_;
    events.reset = mapping.reset && !reset_;
    events.reverse = mapping.reverse && !reverse_;
    shiftUp_ = mapping.shiftUp;
    shiftDown_ = mapping.shiftDown;
    reset_ = mapping.reset;
    reverse_ = mapping.reverse;
    return events;
}

} // namespace kinetra
