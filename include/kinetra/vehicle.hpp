#pragma once

#include "kinetra/tire.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace kinetra {

// Vehicle defaults are provisional R8-class estimates for a rear-wheel-drive
// planar model. Mass, inertia, proportions and tire parameters require
// measurement before calibration claims.
struct VehicleConfig {
    double mass{1560.0};          // kg
    double yawInertia{2300.0};    // kg m^2
    double cgToFront{1.51};       // m, CG to front axle
    double cgToRear{1.14};        // m, CG to rear axle
    double trackWidth{1.62};      // m
    double cgHeight{0.45};        // m
    double maxSteerAngle{0.55};   // rad at full steering input
    double wheelInertia{1.2};     // kg m^2 per wheel
    double maxBrakeTorque{16000.0}; // N m total at full brake demand
    double brakeBiasFront{0.62};  // fraction of brake torque on front axle
    double handbrakeTorque{6000.0}; // N m on rear axle at full handbrake
    double dragArea{0.65};        // Cd * A, m^2
    double downforceArea{0.0};    // Cl * A, m^2
    double downforceFrontShare{0.45};
    double rollStiffnessFront{0.50}; // fraction of lateral load transfer
    double airDensity{1.225};     // kg/m^3
    TireConfig tire{};

    [[nodiscard]] double wheelbase() const { return cgToFront + cgToRear; }
    void validate() const;
};

struct VehicleInput {
    double steer{};       // -1..1, positive left
    double brake{};       // 0..1 service brake
    double handbrake{};   // 0..1
    double surfaceGrip{1.0}; // tire grip multiplier (1 on track, lower off track)
};

enum WheelIndex : int { frontLeft = 0, frontRight = 1, rearLeft = 2, rearRight = 3 };

struct VehicleState {
    double time{}, x{}, y{}, yaw{};
    double vx{}, vy{}, yawRate{};
    double ax{}, ay{}; // body-frame specific forces used for quasi-static load transfer
    double steerAngle{};
    std::array<double, 4> wheelOmega{};   // rad/s, positive forward rolling
    std::array<double, 4> slipRatio{};    // relaxed
    std::array<double, 4> slipAngle{};    // relaxed, wheel frame
    std::array<double, 4> longitudinalForce{}; // wheel frame, N
    std::array<double, 4> lateralForce{};      // wheel frame, N
    std::array<double, 4> normalLoad{};        // N
    std::array<double, 4> brakeTorque{};       // signed torque applied by brakes, N m
    [[nodiscard]] double speed() const { return std::hypot(vx, vy); }
    [[nodiscard]] double drivenAxleOmega() const { return 0.5 * (wheelOmega[rearLeft] + wheelOmega[rearRight]); }
};

// Four-wheel planar vehicle with combined-slip tires, quasi-static weight
// transfer and rear-wheel drive. The caller supplies the driven-axle torque
// from kinetra::Driveline (split equally across the rear wheels for the open
// differential approximation) and the gearbox reflected inertia.
class Vehicle {
public:
    struct AxleLoad {
        double omega{};          // mean driven wheel speed, rad/s
        double inertia{};        // total driven wheel inertia (excluding gearbox)
        double externalTorque{}; // signed tire + brake torque on driven wheels, N m
    };

    explicit Vehicle(VehicleConfig config = {}, VehicleState initial = {});
    void reset(VehicleState initial = {});
    [[nodiscard]] const VehicleConfig& config() const { return config_; }
    [[nodiscard]] const VehicleState& state() const { return state_; }
    [[nodiscard]] AxleLoad drivenAxleLoad() const;
    void step(double dt, const VehicleInput& input, double drivenAxleTorque,
              double reflectedDrivenInertia = 0.0);

private:
    VehicleConfig config_;
    VehicleState state_;
    double lastAxleExternalTorque_{};
};

} // namespace kinetra
