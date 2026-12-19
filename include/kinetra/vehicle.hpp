#pragma once

#include "kinetra/math.hpp"
#include "kinetra/tire.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace kinetra {

// Vehicle defaults are provisional R8-class estimates. Mass, inertia,
// proportions, suspension rates and tire parameters require measurement
// before calibration claims. The model is a 14-DOF 3D car: rigid 6-DOF
// sprung chassis (x, y, z, roll, pitch, yaw), four unsprung vertical wheel
// DOF and four wheel-spin DOF. Unsprung masses carry vertical motion only;
// horizontal tire forces act on the sprung chassis at the contact patches, so
// horizontal acceleration and steering grip capacity both use sprungMass().
struct VehicleConfig {
    double mass{1560.0};          // kg, total including unsprung masses
    double yawInertia{2300.0};    // kg m^2, yaw about body z
    double rollInertia{520.0};    // kg m^2, roll about body x
    double pitchInertia{1850.0};  // kg m^2, pitch about body y
    double cgToFront{1.51};       // m, CG to front axle (mid-engine layout, rear-biased)
    double cgToRear{1.14};        // m, CG to rear axle
    double trackWidth{1.62};      // m
    double cgHeight{0.45};        // m, static CG height above flat ground
    double maxSteerAngle{0.55};   // rad at full steering input (bicycle-equivalent angle)
    double wheelInertia{1.2};     // kg m^2 per wheel
    double maxBrakeTorque{16000.0}; // N m total at full brake demand (vehicle brakes)
    double brakeBiasFront{0.62};  // fraction of brake torque on front axle
    double handbrakeTorque{6000.0}; // N m on rear axle at full handbrake
    double dragArea{0.65};        // Cd * A, m^2
    double downforceArea{0.0};    // Cl * A, m^2
    double downforceFrontShare{0.45};
    // Deprecated legacy quasi-static front roll share accepted for JSON/source
    // compatibility; it is ignored by the 14-DOF physics. The actual roll
    // stiffness and front share are derived from spring rates and ARB rates
    // (see rollStiffnessFrontShare()).
    double rollStiffnessFront{0.50};
    double airDensity{1.225};     // kg/m^3

    // 3D platform and suspension parameters (provisional).
    double unsprungMass{25.0};            // kg per wheel/tire/brake assembly
    double suspensionStiffnessFront{55000.0}; // N/m per corner wheel rate
    double suspensionStiffnessRear{65000.0};
    double suspensionDampingFront{4000.0};    // N s/m per corner reference damping rate
    double suspensionDampingRear{4500.0};
    // Fraction of damper rate allocated to compression: compression rate is
    // 2*f*C, rebound rate is 2*(1-f)*C. 0.5 is the legacy symmetric damper and
    // reproduces the original linear force exactly; values below 0.5 give the
    // common stiffer-rebound/softer-compression asymmetry.
    double damperCompressionFraction{0.5};
    // Optional digressive blow-off: 0 disables (legacy linear damper); when
    // positive, damper velocity above this threshold is scaled by
    // damperBlowoffFactor while force stays continuous.
    double damperBlowoffVelocity{0.0};    // m/s
    double damperBlowoffFactor{1.0};      // fraction of rate above threshold (0, 1]
    double antiRollStiffnessFront{8000.0};    // N/m per compression difference across axle
    double antiRollStiffnessRear{13000.0};
    double tireVerticalStiffness{220000.0};   // N/m per tire
    double tireVerticalDamping{500.0};        // N s/m per tire
    double maxSuspensionCompression{0.07};    // m travel before bump stop
    double maxSuspensionRebound{0.06};        // m droop travel before rebound stop
    double bumpStopStiffness{250000.0};       // N/m beyond compression travel
    double reboundStopStiffness{250000.0};    // N/m beyond rebound travel
    double bumpStopDamping{4000.0};           // N s/m beyond compression travel
    double reboundStopDamping{4000.0};        // N s/m beyond rebound travel
    double suspensionCamberGain{0.65};        // rad inward camber per m compression travel
    double bumpSteerGain{0.05};               // rad toe per m compression travel
    TireConfig tire{};

    [[nodiscard]] double wheelbase() const { return cgToFront + cgToRear; }
    [[nodiscard]] double sprungMass() const { return mass - 4.0 * unsprungMass; }
    [[nodiscard]] double frontShare() const { return cgToRear / wheelbase(); }
    // Quasi-static roll stiffness from two corner springs and an ARB defined
    // as force = kArb * (compressionLeft - compressionRight): K_roll =
    // 0.5 * trackWidth^2 * (kSpring + 2*kArb) per axle.
    [[nodiscard]] double frontRollStiffness() const {
        return 0.5 * trackWidth * trackWidth * (suspensionStiffnessFront + 2.0 * antiRollStiffnessFront);
    }
    [[nodiscard]] double rearRollStiffness() const {
        return 0.5 * trackWidth * trackWidth * (suspensionStiffnessRear + 2.0 * antiRollStiffnessRear);
    }
    [[nodiscard]] double rollStiffnessFrontShare() const {
        const double total = frontRollStiffness() + rearRollStiffness();
        return total > 0.0 ? frontRollStiffness() / total : 0.0;
    }
    void validate() const;
};

struct VehicleInput {
    double steer{};          // -1..1, positive left
    double brake{};          // 0..1 service brake
    double handbrake{};      // 0..1
    double surfaceGrip{1.0}; // tire grip multiplier (1 on track, lower off track)
    // Local ground plane at the vehicle reference point (CG): z = surfaceHeight
    // + surfaceSlopeX * dx + surfaceSlopeY * dy, with dx/dy in world metres.
    double surfaceHeight{};
    double surfaceSlopeX{};
    double surfaceSlopeY{};
    // Per-wheel stability-control brake torque capacities, N m. These are
    // additive to service/handbrake capacities and obey the same static hold.
    std::array<double, 4> escBrakeTorque{};
};

enum WheelIndex : int { frontLeft = 0, frontRight = 1, rearLeft = 2, rearRight = 3 };

struct VehicleState {
    double time{}, x{}, y{}, z{}; // m, CG position (body x forward, y left, z up)
    double yaw{}, roll{}, pitch{}; // rad, derived body Euler angles (ISO 8855)
    double vx{}, vy{}, vz{};       // m/s, body-frame CG velocity
    double yawRate{}, rollRate{}, pitchRate{}; // rad/s, body-frame angular velocity
    double ax{}, ay{};             // m/s^2, body-frame horizontal specific force (non-gravity)
    double steerAngle{};           // rad, bicycle-equivalent front steer angle at road plane (before Ackermann/toe)
    Quat orientation{};            // body-to-world unit quaternion
    std::array<double, 4> wheelOmega{};      // rad/s, positive forward rolling
    std::array<double, 4> slipRatio{};       // relaxed
    std::array<double, 4> slipAngle{};       // relaxed, wheel frame
    std::array<double, 4> longitudinalForce{}; // wheel frame, N (includes rolling resistance)
    std::array<double, 4> lateralForce{};      // wheel frame, N
    std::array<double, 4> normalLoad{};        // N, tire normal force magnitude
    std::array<double, 4> brakeTorque{};       // signed torque applied by brakes, N m
    std::array<double, 4> suspensionCompression{}; // m relative to static equilibrium
    std::array<double, 4> suspensionForce{};   // N upward suspension force on the chassis
    std::array<double, 4> wheelHeight{};       // m, wheel-centre world z
    std::array<double, 4> wheelVerticalVelocity{}; // m/s
    std::array<double, 4> camber{};            // rad, wheel inclination from body roll
    std::array<double, 4> wheelSteerAngle{};   // rad, actual per-wheel road-wheel steer angle (Ackermann + bump steer)
    [[nodiscard]] double speed() const { return std::hypot(vx, vy); }
    [[nodiscard]] double speed3D() const { return std::sqrt(vx * vx + vy * vy + vz * vz); }
    [[nodiscard]] double drivenAxleOmega() const { return 0.5 * (wheelOmega[rearLeft] + wheelOmega[rearRight]); }
};

// 14-DOF 3D vehicle with four-corner spring/damper/anti-roll suspension,
// combined-slip tires, per-wheel drive and brake torques. The caller supplies
// per-wheel drive torque and reflected inertia from the driveline, or the
// legacy single-driven-axle helper for rear-wheel drive tests.
class Vehicle {
public:
    struct WheelLoad {
        double omega{};          // rad/s
        double inertia{};        // kg m^2, wheel inertia only
        double externalTorque{}; // signed tire + brake torque opposing drive, N m
    };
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
    [[nodiscard]] std::array<WheelLoad, 4> wheelLoads() const;
    void step(double dt, const VehicleInput& input, double drivenAxleTorque,
              double reflectedDrivenInertia = 0.0);
    void step(double dt, const VehicleInput& input,
              const std::array<double, 4>& wheelDriveTorque,
              const std::array<double, 4>& reflectedWheelInertia);
    // Resolve a track barrier contact: push the car inward by penetration
    // along the unit inward normal and apply a dissipative bounce impulse.
    void applyBarrierImpulse(double inwardNormalX, double inwardNormalY, double penetration,
                             double restitution = 0.15, double friction = 0.20);
    // Parking/auto-hold: while horizontal speed is below maxSpeed, cancel
    // horizontal body motion and wheel spin so residual contact or gravity
    // forces cannot creep the stationary car.
    void applyStandstillHold(double maxSpeed);

private:
    void initializeVertical();

    VehicleConfig config_;
    VehicleState state_;
    std::array<double, 4> staticCornerSuspensionForce_{};
    std::array<double, 4> staticSuspensionDistance_{};
    std::array<double, 4> lastWheelExternalTorque_{};
};

} // namespace kinetra
