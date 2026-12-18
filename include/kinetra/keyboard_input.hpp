#pragma once

#include "kinetra/driveline.hpp"

#include <string_view>

namespace kinetra {

// Keyboard-only input ergonomics: digital keys are shaped into deterministic,
// physical-time analog requests. Analog gamepad/wheel axes bypass this filter
// and remain direct. These defaults intentionally add no vehicle or driver
// assistance; they only smooth how binary keyboard key states become the same
// DriverInput values an analog device would supply.
//
// Timing defaults (seconds for a full 0 <-> 1 scale traversal):
//   steering build        0.16 s  (holding a steer key from centre to full lock)
//   steering return       0.11 s  (releasing both keys to centre)
//   steering opposite    0.07 s  (unwinding an existing steer before crossing
//                                  centre when the opposite key is pressed)
//   throttle rise/fall    0.25 / 0.16 s
//   brake rise/fall       0.12 / 0.10 s
// Holding a pedal key reaches exactly 1.0 and holds it, so full throttle and
// full braking remain available; releases return cleanly to zero. Linear rates
// make tap strength proportional to hold time and let short taps make small
// corrections without fragile tap-detection timers.
struct KeyboardInputConfig {
    double steeringBuildTime{0.16};        // s, centre -> full lock
    double steeringReturnTime{0.11};       // s, full lock -> centre after release
    double steeringOppositeLockTime{0.07}; // s, full-scale rate unwinding toward centre
    double throttleRiseTime{0.25};         // s, 0 -> 1 while throttle held
    double throttleFallTime{0.16};         // s, 1 -> 0 after throttle release
    double brakeRiseTime{0.12};            // s, 0 -> 1 while brake held
    double brakeFallTime{0.10};            // s, 1 -> 0 after brake release
};

void validateKeyboardInputConfig(const KeyboardInputConfig& config);

struct KeyboardInputRaw {
    bool steerLeft{};
    bool steerRight{};
    bool throttle{};
    bool brake{};
};

struct KeyboardInputState {
    double steer{};    // -1..1, positive left (same convention as DriverInput::steer)
    double throttle{}; // 0..1
    double brake{};    // 0..1
};

// Deterministic rate-limited keyboard filter. update() advances in physical
// time (seconds) and never depends on render cadence beyond the supplied dt.
class KeyboardInputFilter {
public:
    explicit KeyboardInputFilter(KeyboardInputConfig config = {});

    void reset();
    [[nodiscard]] const KeyboardInputConfig& config() const { return config_; }
    [[nodiscard]] const KeyboardInputState& state() const { return state_; }
    KeyboardInputState update(const KeyboardInputRaw& raw, double dt);

private:
    KeyboardInputConfig config_;
    KeyboardInputState state_{};
};

enum class ShiftGateResult {
    allowed,
    overRev,
    reverseTooFast,
    invalidGear,
    noChange,
};

[[nodiscard]] std::string_view shiftGateResultId(ShiftGateResult result);

// Input-layer gear-selection guard for digital shift buttons. It mirrors the
// existing DriveSession candidate rules (range, reverse only near standstill,
// 1st -> reverse/neutral semantics) and additionally rejects an obvious
// over-rev downshift whose predicted engine speed in the target forward gear
// would exceed the configured limiter. The DriveSession itself still owns all
// transmission behavior, shift timing, clutch requirements and the limiter-
// aware automatic/DCT schedule; this helper only decides whether a digital
// request pulse needs to be forwarded.
[[nodiscard]] ShiftGateResult evaluateKeyboardShiftGate(
    const DrivelineConfig& driveline,
    double tireRadius,
    double engineLimitRpm,
    int currentGear,
    bool shiftUp,
    double speedMps);

} // namespace kinetra
