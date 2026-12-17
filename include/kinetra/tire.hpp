#pragma once

#include <stdexcept>
#include <string_view>

namespace kinetra {

// Provisional generic tire parameters. Peak friction, stiffness and load
// sensitivity are model assumptions, not measured tire data.
struct TireConfig {
    double radius{0.34};              // m
    double peakFriction{1.15};        // dimensionless dry-asphalt friction coefficient
    double peakSlipRatio{0.12};       // dimensionless
    double peakSlipAngle{0.14};       // rad
    double shapeB{2.30};
    double shapeC{1.50};
    double shapeE{0.50};
    double loadReference{4000.0};     // N
    double loadSensitivity{0.06};     // relative friction change per (Fz/ref - 1)
    double relaxationLength{0.50};    // m
    double lowSpeed{1.0};             // m/s floor for slip and relaxation
    double rollingResistance{0.012};  // dimensionless coefficient

    void validate() const;
};

struct TireForce {
    double longitudinal{}; // N along the wheel forward axis
    double lateral{};      // N along the wheel left axis
    double magnitude{};    // N combined contact force magnitude
};

// Combined-slip Magic-Formula-shaped tire force. Slip ratio kappa is positive
// when the wheel spins faster than the ground; slip angle alpha is the wheel
// frame lateral velocity angle (positive when the contact patch slides left).
// The lateral force opposes that lateral slip.
[[nodiscard]] TireForce tireForces(const TireConfig& config, double normalLoad,
                                   double slipRatio, double slipAngle, double gripScale = 1.0);
[[nodiscard]] double tireRollingResistance(const TireConfig& config, double normalLoad,
                                           double longitudinalVelocity);

} // namespace kinetra
