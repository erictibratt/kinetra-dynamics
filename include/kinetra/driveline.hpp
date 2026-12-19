#pragma once

#include <array>
#include <stdexcept>
#include <string_view>

namespace kinetra {

enum class DriveLayout { rearWheelDrive = 0, frontWheelDrive = 1, allWheelDrive = 2 };

struct DriveLayoutPresetInfo {
    DriveLayout layout;
    std::string_view id;
    std::string_view label;
};

// Ordered for the interactive DRIVELINE selector (AWD, RWD, FWD).
inline constexpr std::array<DriveLayoutPresetInfo, 3> driveLayoutPresets{{
    {DriveLayout::allWheelDrive, "awd", "AWD"},
    {DriveLayout::rearWheelDrive, "rwd", "RWD"},
    {DriveLayout::frontWheelDrive, "fwd", "FWD"},
}};

[[nodiscard]] std::string_view driveLayoutId(DriveLayout layout);
[[nodiscard]] std::string_view driveLayoutLabel(DriveLayout layout);
// Accepts awd/rwd/fwd (case-insensitive) and the all-/rear-/front-wheel-drive
// aliases. The canonical ids round-trip through JSON presets.
[[nodiscard]] bool parseDriveLayout(std::string_view name, DriveLayout& result);

// Driveline parameters are provisional defaults. Gear ratios and clutch/brake
// capacities need vehicle measurements before being treated as calibrated.
struct DrivelineConfig {
    std::array<double, 6> gearRatios{3.13, 2.12, 1.50, 1.17, 0.95, 0.82};
    double reverseRatio{-3.40};
    double finalDrive{3.73};
    double efficiency{0.92};
    double maxClutchTorque{650.0}; // N m at full engagement
    double gearboxInertia{0.02};   // kg m^2 on the gearbox input shaft
    // Legacy standalone Driveline::couple API brake torque at the driven axle.
    // DriveSession passes brake=0 to the driveline and brakes through
    // VehicleConfig::maxBrakeTorque instead; kept for compatibility/tests.
    double maxBrakeTorque{12000.0};

    // Per-wheel torque distribution and limited-slip coupling (provisional).
    DriveLayout layout{DriveLayout::allWheelDrive};
    double frontTorqueShare{0.40};       // AWD centre-differential static front share
    double rearLsdStiffness{900.0};      // N m per rad/s rear wheel speed difference
    double rearLsdTorqueCapacity{250.0}; // N m maximum rear left/right transfer
    double frontLsdStiffness{600.0};
    double frontLsdTorqueCapacity{150.0};
    double centreLsdStiffness{1200.0};   // N m per rad/s front/rear axle average difference
    double centreLsdTorqueCapacity{300.0};

    [[nodiscard]] int gearCount() const { return static_cast<int>(gearRatios.size()); }
    // Signed total ratio: reverse negative, neutral zero, forward positive.
    [[nodiscard]] double totalRatio(int gear) const;
    void validate() const;
};

struct DriveInput {
    double clutch{}; // 0 disengaged .. 1 full capacity
    int gear{};      // -1 reverse, 0 neutral, 1..gearCount forward
    double brake{};  // 0..1 service-brake demand
};

struct DrivelineOutput {
    double ratio{};             // signed total ratio, zero in neutral
    double clutchTorque{};      // positive torque transmitted engine -> gearbox
    double crankTorque{};       // signed reaction torque on the engine crank
    double wheelTorque{};       // signed drive torque on the driven axle/wheel
    double wheelBrakeTorque{};  // nonnegative brake torque magnitude at the axle
    double reflectedInertia{};  // gearbox input inertia reflected to the driven axle
    double slip{};              // engine speed minus gearbox-input speed
    double slipPower{};         // W dissipated in the slipping clutch
    double gearLossPower{};     // W dissipated in the gear mesh
    bool locked{};
    bool slipping{};
};

// Result of coupling the engine/gearbox output to all four wheels. The
// aggregate field carries the clutch/crank reaction and total gearbox output
// torque; wheelTorque/reflectedInertia carry the per-wheel drive torque and
// reflected gearbox inertia to pass to Vehicle::step. wheel order is
// frontLeft, frontRight, rearLeft, rearRight.
struct WheelDrivelineOutput {
    DrivelineOutput aggregate{};
    std::array<double, 4> wheelTorque{};
    std::array<double, 4> reflectedInertia{};
    std::array<double, 4> torqueShare{};
    double centreTransfer{};
    double frontLsdTransfer{};
    double rearLsdTransfer{};
};

// Computes the torque coupling between an engine crank and a driven axle.
// The caller integrates the engine and wheel speeds. When the clutch locks,
// the returned torques satisfy the shared engine + gearbox-input + wheel
// acceleration constraint, including reflected inertia and gear efficiency.
class Driveline {
public:
    explicit Driveline(DrivelineConfig config = {});

    [[nodiscard]] const DrivelineConfig& config() const { return config_; }
    [[nodiscard]] DrivelineOutput couple(
        double engineOmega,
        double engineTorque,
        double engineInertia,
        double wheelOmega,
        double wheelInertia,
        double wheelLoadTorque,
        const DriveInput& input,
        double dt) const;
    [[nodiscard]] WheelDrivelineOutput coupleWheels(
        double engineOmega,
        double engineTorque,
        double engineInertia,
        const std::array<double, 4>& wheelOmega,
        const std::array<double, 4>& wheelInertia,
        const std::array<double, 4>& wheelLoadTorque,
        const DriveInput& input,
        double dt) const;

private:
    DrivelineConfig config_;
};

} // namespace kinetra
