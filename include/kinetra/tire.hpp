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
    double shapeB{2.30};              // normalized-slip scale (> 0)
    double shapeC{1.50};              // peak/falloff shape, validated in (1, 2] to prevent sign inversion
    double shapeE{0.50};              // curvature modifier in [0, 1)
    double loadReference{4000.0};     // N
    double loadSensitivity{0.06};     // relative friction change per (Fz/ref - 1)
    double relaxationLength{0.50};    // m
    double lowSpeed{1.0};             // m/s floor for slip and relaxation
    double rollingResistance{0.012};  // dimensionless coefficient
    double camberStiffness{0.85};     // rad of effective slip angle per rad camber
    double camberGripLoss{0.15};      // relative peak friction loss per rad |camber|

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
// The lateral force opposes that lateral slip. Camber is the wheel inclination
// in radians (positive leaning left); it adds camber thrust and slightly
// reduces peak grip.
[[nodiscard]] TireForce tireForces(const TireConfig& config, double normalLoad,
                                   double slipRatio, double slipAngle, double gripScale = 1.0,
                                   double camber = 0.0);
[[nodiscard]] double tireRollingResistance(const TireConfig& config, double normalLoad,
                                           double longitudinalVelocity);

} // namespace kinetra
