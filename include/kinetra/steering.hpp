#pragma once

#include "kinetra/vehicle.hpp"

#include <optional>

namespace kinetra {

// Driver steering/assist tuning. Defaults preserve the safe assisted mapping;
// raw mode is an explicit opt-in that maps driver steering linearly toward the
// road-wheel angle without speed-sensitive attenuation, yaw-rate auto-
// countersteer or friction-circle limiting so a skilled driver can hold the
// tires at or beyond peak slip.
struct SteeringOptions {
    double smoothing{0.04};                 // s closure time constant applied to the final command
    double assistLimit{12.0};               // m/s^2 upper lateral acceleration target at speed
    double gripMargin{0.92};                // fraction of current tire lateral capacity usable by assist
    double understeerGradient{0.0020};      // rad/(m/s^2) feedforward steering angle compensation
    bool yawRateAssist{true};               // yaw-rate target PI trim with automatic countersteer
    double yawRateGain{0.12};               // rad of front steer per rad/s yaw-rate error
    double yawIntegralGain{0.25};           // rad of front steer per integrated rad/s error
    double yawTrimLimit{0.14};              // rad, maximum yaw-rate steering correction
    bool raw{false};                        // opt-in raw/direct steering (no assist/auto-countersteer)

    void validate() const;
};

// Explicit CLI/JSON overrides for preset steering fields.
struct SteeringOverrides {
    std::optional<double> smoothing;
    std::optional<double> assistLimit;
    std::optional<double> gripMargin;
    std::optional<double> understeerGradient;
    std::optional<bool> yawRateAssist;
    std::optional<double> yawRateGain;
    std::optional<double> yawIntegralGain;
    std::optional<double> yawTrimLimit;
    std::optional<bool> raw;

    [[nodiscard]] bool empty() const;
    void applyTo(SteeringOptions& options) const;
};

// Sum of available per-tire lateral force capacity from the current normal
// loads and tire load sensitivity, divided by the sprung chassis mass because
// horizontal tire reactions accelerate the sprung chassis in this 14-DOF
// model (the unsprung masses carry vertical motion only).
[[nodiscard]] double lateralGripCapacity(const VehicleConfig& config, const VehicleState& state,
                                         double surfaceGrip);

struct SteeringControllerInput {
    double dt{};                 // s, physical step
    double steerInput{};         // -1..1, positive left
    double speed{};              // m/s, body horizontal speed magnitude
    double vx{};                 // m/s, signed body longitudinal velocity
    double longitudinalAccel{};  // m/s^2, body longitudinal specific force
    double yawRate{};            // rad/s
    double frontSlipAngle{};     // rad, max absolute front relaxed slip angle
    double nominalCapacity{};    // m/s^2, lateral capacity at surfaceGrip = 1
    double surfaceCapacity{};    // m/s^2, lateral capacity at current surface grip
    double maxSteerAngle{};      // rad
    double wheelbase{};          // m
    double peakSlipAngle{};      // rad
};

struct SteeringControllerOutput {
    double steerCommand{};       // -1..1, smoothed command supplied to VehicleInput::steer
    double lateralLimit{};       // m/s^2, surface-limited steering lateral target
    double nominalLateralLimit{}; // m/s^2, nominal-grip limit used for feedforward authority
    double yawRateTarget{};      // rad/s, forward yaw-rate target (0 when inactive/raw)
    double steeringTrim{};       // rad, yaw-rate trim added to feedforward bicycle angle
    double feedforward{};        // -1..1, assisted/raw feedforward request before yaw trim
    double assistFactor{};       // 0..1 speed-sensitive feedforward scale
    double yawIntegral{};        // rad, bounded yaw-error integrator state
    double yawAssistBlend{};     // 0..1 smooth forward-speed activation
};

class SteeringController {
public:
    explicit SteeringController(SteeringOptions options = {});

    void configure(SteeringOptions options);
    // Live yaw-assist branch toggle without resetting the smoothed command or
    // other steering state; the integrator is cleared by update() when off.
    void setYawRateAssist(bool enabled) noexcept { options_.yawRateAssist = enabled; }
    void reset();
    [[nodiscard]] const SteeringOptions& options() const { return options_; }
    [[nodiscard]] const SteeringControllerOutput& output() const { return output_; }
    // Advances one physical step and returns the updated output.
    [[nodiscard]] const SteeringControllerOutput& update(const SteeringControllerInput& input);

private:
    SteeringOptions options_;
    SteeringControllerOutput output_;
    double yawIntegral_{};
    double smoothedSteer_{};
};

} // namespace kinetra
