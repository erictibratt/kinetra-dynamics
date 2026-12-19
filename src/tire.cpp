#include "kinetra/tire.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace kinetra {
namespace {

void requireFinite(double value, std::string_view name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

} // namespace

void TireConfig::validate() const {
    requireFinite(radius, "tire radius");
    requireFinite(peakFriction, "tire peak friction");
    requireFinite(peakSlipRatio, "tire peak slip ratio");
    requireFinite(peakSlipAngle, "tire peak slip angle");
    requireFinite(shapeB, "tire shape B");
    requireFinite(shapeC, "tire shape C");
    requireFinite(shapeE, "tire shape E");
    requireFinite(loadReference, "tire load reference");
    requireFinite(loadSensitivity, "tire load sensitivity");
    requireFinite(relaxationLength, "tire relaxation length");
    requireFinite(lowSpeed, "tire low-speed floor");
    requireFinite(rollingResistance, "tire rolling resistance");
    requireFinite(camberStiffness, "tire camber stiffness");
    requireFinite(camberGripLoss, "tire camber grip loss");
    if (!(radius > 0)) throw std::invalid_argument("tire radius must be positive");
    if (!(peakFriction > 0)) throw std::invalid_argument("tire peak friction must be positive");
    if (!(peakSlipRatio > 0)) throw std::invalid_argument("tire peak slip ratio must be positive");
    if (!(peakSlipAngle > 0 && peakSlipAngle < 1.3)) throw std::invalid_argument("tire peak slip angle out of range");
    // The Magic-Formula-shaped argument C*atan(bs - E*(bs - atan(bs))) grows
    // monotonically to C*pi/2. Requiring 1 < C <= 2 guarantees sin() reaches
    // its peak once, then decreases monotonically without ever becoming
    // negative (which would reverse/invert tire force at large slip).
    if (!(shapeB > 0 && shapeC > 1.0 && shapeC <= 2.0 && shapeE >= 0 && shapeE < 1))
        throw std::invalid_argument("tire shape coefficients out of range (C in (1, 2], E in [0, 1))");
    if (!(loadReference > 0 && loadSensitivity >= 0 && loadSensitivity <= 1))
        throw std::invalid_argument("tire load parameters out of range");
    if (!(relaxationLength >= 0 && lowSpeed > 0 && rollingResistance >= 0))
        throw std::invalid_argument("tire relaxation or rolling resistance out of range");
    if (!(camberStiffness >= 0 && camberGripLoss >= 0))
        throw std::invalid_argument("tire camber parameters out of range");
}

TireForce tireForces(const TireConfig& config, double normalLoad,
                     double slipRatio, double slipAngle, double gripScale, double camber) {
    if (!(normalLoad > 0) || !std::isfinite(slipRatio) || !std::isfinite(slipAngle)
        || !std::isfinite(gripScale) || !(gripScale > 0) || !std::isfinite(camber)) return {};
    const double loadRatio = std::clamp(normalLoad / config.loadReference, 0.05, 3.0);
    const double loadScale = std::clamp(1.0 - config.loadSensitivity * (loadRatio - 1.0), 0.35, 1.35);
    const double camberAngle = std::clamp(camber, -0.6, 0.6);
    const double friction = config.peakFriction * gripScale * loadScale
                          * std::max(0.2, 1.0 - config.camberGripLoss * std::abs(camberAngle));
    const double normalizedRatio = slipRatio / config.peakSlipRatio;
    const double lateralTangent = std::tan(std::clamp(slipAngle, -1.25, 1.25));
    const double normalizedAngle = -(lateralTangent + config.camberStiffness * camberAngle)
                                 / std::tan(config.peakSlipAngle);
    const double slipMagnitude = std::hypot(normalizedRatio, normalizedAngle);
    if (!(slipMagnitude > 1e-12)) return {};
    const double bs = config.shapeB * slipMagnitude;
    const double shapedArgument = config.shapeC * std::atan(bs - config.shapeE * (bs - std::atan(bs)));
    const double magnitude = friction * normalLoad * std::sin(shapedArgument);
    TireForce result;
    result.magnitude = magnitude;
    result.longitudinal = magnitude * normalizedRatio / slipMagnitude;
    result.lateral = magnitude * normalizedAngle / slipMagnitude;
    return result;
}

double tireRollingResistance(const TireConfig& config, double normalLoad, double longitudinalVelocity) {
    if (!(normalLoad > 0) || !std::isfinite(longitudinalVelocity)) return 0;
    const double speed = std::tanh(longitudinalVelocity / std::max(0.25, 0.5 * config.lowSpeed));
    return -config.rollingResistance * normalLoad * speed;
}

} // namespace kinetra
