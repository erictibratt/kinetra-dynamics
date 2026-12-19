#pragma once

#include <cstdint>

namespace kinetra {

// Standard XInput button bit masks (XInput 1.3/1.4 wButtons layout).
namespace xinputButton {
inline constexpr std::uint16_t dpadUp = 0x0001;
inline constexpr std::uint16_t dpadDown = 0x0002;
inline constexpr std::uint16_t dpadLeft = 0x0004;
inline constexpr std::uint16_t dpadRight = 0x0008;
inline constexpr std::uint16_t start = 0x0010;
inline constexpr std::uint16_t back = 0x0020;
inline constexpr std::uint16_t leftThumb = 0x0040;
inline constexpr std::uint16_t rightThumb = 0x0080;
inline constexpr std::uint16_t leftShoulder = 0x0100;
inline constexpr std::uint16_t rightShoulder = 0x0200;
inline constexpr std::uint16_t a = 0x1000;
inline constexpr std::uint16_t b = 0x2000;
inline constexpr std::uint16_t x = 0x4000;
inline constexpr std::uint16_t y = 0x8000;
} // namespace xinputButton

// Raw device state decoded by the desktop frontend from XInputGetState.
struct GamepadRawState {
    std::int16_t thumbLeftX{};
    std::int16_t thumbLeftY{};
    std::uint8_t leftTrigger{};
    std::uint8_t rightTrigger{};
    std::uint16_t buttons{};
};

struct GamepadDeadzoneConfig {
    // Radial deadzone applied to the combined left thumbstick vector,
    // followed by linear rescaling so full deflection still maps to 1.0.
    // This removes the old discontinuous per-axis 0.12 cutoff while keeping
    // analog stick authority direct.
    double leftStickRadial{0.12};
    // Optional per-trigger deadzone/rescale; 0 preserves the legacy direct
    // trigger response.
    double trigger{0.0};
};

void validateGamepadDeadzoneConfig(const GamepadDeadzoneConfig& config);

struct GamepadMapping {
    double throttle{};
    double brake{};
    double steer{}; // -1..1, Kinetra convention: positive left
    bool handbrake{};
    bool clutch{};
    bool shiftUp{};
    bool shiftDown{};
    bool reset{};
    bool reverse{};
};

// Deterministic pure controller mapping: left stick radial-deadzone steering
// and combined stick-Y/triggers throttle & brake, LB clutch, A handbrake,
// X/B shift up/down, Y reset and D-pad down reverse.
[[nodiscard]] GamepadMapping mapGamepadState(const GamepadRawState& raw,
                                             const GamepadDeadzoneConfig& deadzone = {});

struct GamepadButtonEvents {
    bool shiftUp{};
    bool shiftDown{};
    bool reset{};
    bool reverse{};

    [[nodiscard]] bool any() const { return shiftUp || shiftDown || reset || reverse; }
};

// Rising-edge detector for discrete controller actions. reset() clears both
// edges and latched button states (focus loss); synchronize() arms the latch
// from the next device sample without emitting events (focus regain).
class GamepadEdgeTracker {
public:
    void reset();
    void synchronize(const GamepadMapping& mapping);
    [[nodiscard]] GamepadButtonEvents update(const GamepadMapping& mapping);

private:
    bool shiftUp_{};
    bool shiftDown_{};
    bool reset_{};
    bool reverse_{};
};

} // namespace kinetra
