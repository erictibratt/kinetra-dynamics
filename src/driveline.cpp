#include "kinetra/driveline.hpp"

#include <algorithm>
#include <cmath>

namespace kinetra {
namespace {

void requireFinite(double value, std::string_view name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

} // namespace

double DrivelineConfig::totalRatio(int gear) const {
    if (gear == 0) return 0;
    if (gear == -1) return reverseRatio * finalDrive;
    if (gear < 0 || gear > gearCount())
        throw std::invalid_argument("gear is outside the configured driveline range");
    return gearRatios[static_cast<std::size_t>(gear - 1)] * finalDrive;
}

void DrivelineConfig::validate() const {
    if (gearRatios.empty()) throw std::invalid_argument("driveline needs at least one forward gear");
    for (double ratio : gearRatios) {
        if (!(std::isfinite(ratio) && ratio > 0))
            throw std::invalid_argument("forward gear ratios must be positive and finite");
    }
    if (!(std::isfinite(reverseRatio) && reverseRatio < 0))
        throw std::invalid_argument("reverse ratio must be negative and finite");
    if (!(std::isfinite(finalDrive) && finalDrive > 0))
        throw std::invalid_argument("final drive must be positive and finite");
    if (!(std::isfinite(efficiency) && efficiency > 0 && efficiency <= 1))
        throw std::invalid_argument("driveline efficiency must be in (0, 1]");
    if (!(std::isfinite(maxClutchTorque) && maxClutchTorque >= 0))
        throw std::invalid_argument("clutch torque capacity must be finite and nonnegative");
    if (!(std::isfinite(gearboxInertia) && gearboxInertia >= 0))
        throw std::invalid_argument("gearbox inertia must be finite and nonnegative");
    if (!(std::isfinite(maxBrakeTorque) && maxBrakeTorque >= 0))
        throw std::invalid_argument("brake torque capacity must be finite and nonnegative");
}

Driveline::Driveline(DrivelineConfig config) : config_(config) {
    config_.validate();
}

DrivelineOutput Driveline::couple(
    double engineOmega,
    double engineTorque,
    double engineInertia,
    double wheelOmega,
    double wheelInertia,
    double wheelLoadTorque,
    const DriveInput& input,
    double dt) const {
    requireFinite(engineOmega, "engine speed");
    requireFinite(engineTorque, "engine torque");
    requireFinite(engineInertia, "engine inertia");
    requireFinite(wheelOmega, "wheel speed");
    requireFinite(wheelInertia, "wheel inertia");
    requireFinite(wheelLoadTorque, "wheel load torque");
    requireFinite(input.clutch, "clutch input");
    requireFinite(input.brake, "brake input");
    requireFinite(dt, "driveline timestep");
    if (!(dt > 0)) throw std::invalid_argument("driveline timestep must be positive");
    if (!(engineInertia > 0)) throw std::invalid_argument("engine inertia must be positive");
    if (!(wheelInertia > 0)) throw std::invalid_argument("wheel inertia must be positive");
    if (input.gear < -1 || input.gear > config_.gearCount())
        throw std::invalid_argument("gear is outside the configured driveline range");

    const double ratio = config_.totalRatio(input.gear);
    const double brake = std::clamp(input.brake, 0.0, 1.0);
    const double engagement = std::clamp(input.clutch, 0.0, 1.0);

    DrivelineOutput output;
    output.ratio = ratio;
    output.wheelBrakeTorque = brake * config_.maxBrakeTorque;
    if (ratio == 0) return output;

    const double ratioSquared = ratio * ratio;
    output.reflectedInertia = config_.gearboxInertia * ratioSquared;
    const double outputInertia = wheelInertia + output.reflectedInertia;
    const double slip = engineOmega - ratio * wheelOmega;
    output.slip = slip;

    const double capacity = config_.maxClutchTorque * engagement;
    if (capacity <= 0) {
        output.slipping = false;
        return output;
    }

    const double efficiency = config_.efficiency;
    const auto finish = [&](double clutchTorque, bool locked) {
        const double wheelPowerSpeed = ratio * wheelOmega;
        const double inputPower = clutchTorque * wheelPowerSpeed;
        const double transferFactor = inputPower < 0 ? 1.0 / efficiency : efficiency;
        const double wheelTorque = ratio * transferFactor * clutchTorque;
        output.clutchTorque = clutchTorque;
        output.crankTorque = -clutchTorque;
        output.wheelTorque = wheelTorque;
        output.locked = locked;
        output.slipping = !locked;
        output.slipPower = std::abs(clutchTorque * slip);
        output.gearLossPower = std::abs(std::abs(inputPower) - std::abs(wheelTorque * wheelOmega));
        return output;
    };

    // Torque required to make the next engine and gearbox-input speeds equal.
    // The gear-mesh transfer factor depends on power direction (forward drive
    // uses efficiency, overrun/backdrive uses 1/efficiency), so iterate it.
    double synchronizingTorque = 0;
    double transfer = efficiency;
    for (int iteration = 0; iteration < 3; ++iteration) {
        const double denominator = outputInertia + engineInertia * ratioSquared * transfer;
        synchronizingTorque = (outputInertia * engineTorque
                              - engineInertia * ratio * wheelLoadTorque
                              + slip * engineInertia * outputInertia / dt) / denominator;
        const double powerDirection = synchronizingTorque * ratio * wheelOmega;
        const double nextTransfer = powerDirection < 0 ? 1.0 / efficiency : efficiency;
        if (nextTransfer == transfer) break;
        transfer = nextTransfer;
    }

    if (std::abs(synchronizingTorque) <= capacity + 1e-9) {
        return finish(synchronizingTorque, true);
    }

    // Saturated friction: transmit full capacity against relative slip. Once
    // the remaining slip can be closed within one step, the branch above locks
    // the clutch exactly.
    const double direction = std::abs(slip) > 1e-12
        ? (slip > 0 ? 1.0 : -1.0)
        : (synchronizingTorque >= 0 ? 1.0 : -1.0);
    return finish(direction * capacity, false);
}

} // namespace kinetra
