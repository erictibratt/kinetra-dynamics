#include "kinetra/driveline.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

namespace kinetra {
namespace {

void requireFinite(double value, std::string_view name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

std::string normalizedLayoutName(std::string_view name) {
    std::string normalized;
    normalized.reserve(name.size());
    for (const char ch : name)
        normalized.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    return normalized;
}

} // namespace

std::string_view driveLayoutId(DriveLayout layout) {
    for (const auto& preset : driveLayoutPresets)
        if (preset.layout == layout) return preset.id;
    return "awd";
}

std::string_view driveLayoutLabel(DriveLayout layout) {
    for (const auto& preset : driveLayoutPresets)
        if (preset.layout == layout) return preset.label;
    return "AWD";
}

bool parseDriveLayout(std::string_view name, DriveLayout& result) {
    const auto normalized = normalizedLayoutName(name);
    for (const auto& preset : driveLayoutPresets) {
        if (normalized == preset.id) {
            result = preset.layout;
            return true;
        }
    }
    if (normalized == "all-wheel-drive" || normalized == "allwheeldrive" || normalized == "4wd") {
        result = DriveLayout::allWheelDrive;
        return true;
    }
    if (normalized == "rear-wheel-drive" || normalized == "rearwheeldrive") {
        result = DriveLayout::rearWheelDrive;
        return true;
    }
    if (normalized == "front-wheel-drive" || normalized == "frontwheeldrive") {
        result = DriveLayout::frontWheelDrive;
        return true;
    }
    return false;
}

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
    if (layout != DriveLayout::rearWheelDrive && layout != DriveLayout::frontWheelDrive
        && layout != DriveLayout::allWheelDrive)
        throw std::invalid_argument("driveline layout is invalid");
    if (!(std::isfinite(frontTorqueShare) && frontTorqueShare >= 0 && frontTorqueShare <= 1))
        throw std::invalid_argument("front torque share must be in [0, 1]");
    if (!(std::isfinite(rearLsdStiffness) && rearLsdStiffness >= 0
          && std::isfinite(rearLsdTorqueCapacity) && rearLsdTorqueCapacity >= 0
          && std::isfinite(frontLsdStiffness) && frontLsdStiffness >= 0
          && std::isfinite(frontLsdTorqueCapacity) && frontLsdTorqueCapacity >= 0
          && std::isfinite(centreLsdStiffness) && centreLsdStiffness >= 0
          && std::isfinite(centreLsdTorqueCapacity) && centreLsdTorqueCapacity >= 0))
        throw std::invalid_argument("limited-slip parameters must be finite and nonnegative");
}

Driveline::Driveline(DrivelineConfig config) : config_(config) {
    config_.validate();
}

WheelDrivelineOutput Driveline::coupleWheels(
    double engineOmega,
    double engineTorque,
    double engineInertia,
    const std::array<double, 4>& wheelOmega,
    const std::array<double, 4>& wheelInertia,
    const std::array<double, 4>& wheelLoadTorque,
    const DriveInput& input,
    double dt) const {
    requireFinite(engineOmega, "engine speed");
    requireFinite(engineTorque, "engine torque");
    requireFinite(engineInertia, "engine inertia");
    requireFinite(dt, "driveline timestep");
    if (!(engineInertia > 0) || !(dt > 0)) throw std::invalid_argument("invalid driveline inertia or timestep");
    for (int i = 0; i < 4; ++i) {
        requireFinite(wheelOmega[static_cast<std::size_t>(i)], "wheel speed");
        requireFinite(wheelInertia[static_cast<std::size_t>(i)], "wheel inertia");
        requireFinite(wheelLoadTorque[static_cast<std::size_t>(i)], "wheel load torque");
        if (!(wheelInertia[static_cast<std::size_t>(i)] > 0))
            throw std::invalid_argument("wheel inertia must be positive");
    }
    WheelDrivelineOutput result;
    std::array<double, 4> share{};
    switch (config_.layout) {
    case DriveLayout::rearWheelDrive:
        share[2] = 0.5;
        share[3] = 0.5;
        break;
    case DriveLayout::frontWheelDrive:
        share[0] = 0.5;
        share[1] = 0.5;
        break;
    case DriveLayout::allWheelDrive:
        share[0] = 0.5 * config_.frontTorqueShare;
        share[1] = 0.5 * config_.frontTorqueShare;
        share[2] = 0.5 * (1.0 - config_.frontTorqueShare);
        share[3] = 0.5 * (1.0 - config_.frontTorqueShare);
        break;
    }
    result.torqueShare = share;

    // Aggregate wheel coordinate for open differentials: the gearbox output
    // speed is the torque-share-weighted mean of the driven wheel speeds and
    // the effective inertia/load follow from power and acceleration balance.
    double effectiveOmega = 0.0;
    double inverseInertia = 0.0;
    double weightedLoad = 0.0;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        if (share[index] == 0.0) continue;
        effectiveOmega += share[index] * wheelOmega[index];
        inverseInertia += share[index] * share[index] / wheelInertia[index];
        weightedLoad += share[index] * wheelLoadTorque[index] / wheelInertia[index];
    }
    double effectiveInertia = 0.0;
    double effectiveLoad = 0.0;
    if (inverseInertia > 0.0) {
        effectiveInertia = 1.0 / inverseInertia;
        effectiveLoad = effectiveInertia * weightedLoad;
    } else {
        effectiveInertia = wheelInertia[2] + wheelInertia[3];
    }
    result.aggregate = couple(engineOmega, engineTorque, engineInertia, effectiveOmega,
                              effectiveInertia, effectiveLoad, input, dt);

    const double totalTorque = result.aggregate.wheelTorque;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        result.wheelTorque[index] = share[index] * totalTorque;
        result.reflectedInertia[index] = share[index] * result.aggregate.reflectedInertia;
    }
    if (config_.layout == DriveLayout::allWheelDrive) {
        const double frontAverage = 0.5 * (wheelOmega[0] + wheelOmega[1]);
        const double rearAverage = 0.5 * (wheelOmega[2] + wheelOmega[3]);
        const double transfer = std::clamp(
            config_.centreLsdStiffness * (frontAverage - rearAverage),
            -config_.centreLsdTorqueCapacity, config_.centreLsdTorqueCapacity);
        result.centreTransfer = transfer;
        for (int i = 0; i < 2; ++i) {
            result.wheelTorque[static_cast<std::size_t>(i)] -= 0.5 * transfer;
        }
        for (int i = 2; i < 4; ++i) {
            result.wheelTorque[static_cast<std::size_t>(i)] += 0.5 * transfer;
        }
    }
    if (config_.layout != DriveLayout::frontWheelDrive) {
        // Front-left=0, front-right=1, rear-left=2, rear-right=3.
        const double transfer = std::clamp(
            config_.rearLsdStiffness * (wheelOmega[2] - wheelOmega[3]),
            -config_.rearLsdTorqueCapacity, config_.rearLsdTorqueCapacity);
        result.rearLsdTransfer = transfer;
        result.wheelTorque[2] -= transfer;
        result.wheelTorque[3] += transfer;
    }
    if (config_.layout != DriveLayout::rearWheelDrive) {
        const double transfer = std::clamp(
            config_.frontLsdStiffness * (wheelOmega[0] - wheelOmega[1]),
            -config_.frontLsdTorqueCapacity, config_.frontLsdTorqueCapacity);
        result.frontLsdTransfer = transfer;
        result.wheelTorque[0] -= transfer;
        result.wheelTorque[1] += transfer;
    }
    return result;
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
