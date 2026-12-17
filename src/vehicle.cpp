#include "kinetra/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace kinetra {
namespace {

constexpr double gravity = 9.81;
constexpr double minWheelLoad = 10.0; // N, keeps the tire model well conditioned

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

} // namespace

void VehicleConfig::validate() const {
    requireFinite(mass, "vehicle mass");
    requireFinite(yawInertia, "vehicle yaw inertia");
    requireFinite(cgToFront, "CG to front axle");
    requireFinite(cgToRear, "CG to rear axle");
    requireFinite(trackWidth, "track width");
    requireFinite(cgHeight, "CG height");
    requireFinite(maxSteerAngle, "maximum steer angle");
    requireFinite(wheelInertia, "wheel inertia");
    requireFinite(maxBrakeTorque, "maximum brake torque");
    requireFinite(brakeBiasFront, "brake bias");
    requireFinite(handbrakeTorque, "handbrake torque");
    requireFinite(dragArea, "drag area");
    requireFinite(downforceArea, "downforce area");
    requireFinite(downforceFrontShare, "downforce front share");
    requireFinite(rollStiffnessFront, "roll stiffness front share");
    requireFinite(airDensity, "air density");
    if (!(mass > 0 && yawInertia > 0)) throw std::invalid_argument("vehicle mass and yaw inertia must be positive");
    if (!(cgToFront > 0 && cgToRear > 0)) throw std::invalid_argument("CG axle distances must be positive");
    if (!(trackWidth > 0 && cgHeight > 0)) throw std::invalid_argument("track width and CG height must be positive");
    if (!(maxSteerAngle > 0 && maxSteerAngle < 1.4)) throw std::invalid_argument("maximum steer angle out of range");
    if (!(wheelInertia > 0)) throw std::invalid_argument("wheel inertia must be positive");
    if (!(maxBrakeTorque >= 0 && handbrakeTorque >= 0)) throw std::invalid_argument("brake torques must be nonnegative");
    if (!(brakeBiasFront >= 0 && brakeBiasFront <= 1)) throw std::invalid_argument("brake bias must be in [0,1]");
    if (!(dragArea >= 0 && downforceArea >= 0 && airDensity > 0))
        throw std::invalid_argument("aerodynamic parameters out of range");
    if (!(downforceFrontShare >= 0 && downforceFrontShare <= 1
          && rollStiffnessFront >= 0 && rollStiffnessFront <= 1))
        throw std::invalid_argument("front share out of range");
    tire.validate();
}

Vehicle::Vehicle(VehicleConfig config, VehicleState initial) : config_(config), state_(initial) {
    config_.validate();
}

void Vehicle::reset(VehicleState initial) {
    state_ = initial;
    lastAxleExternalTorque_ = 0;
}

Vehicle::AxleLoad Vehicle::drivenAxleLoad() const {
    AxleLoad load;
    load.omega = state_.drivenAxleOmega();
    load.inertia = 2.0 * config_.wheelInertia;
    load.externalTorque = lastAxleExternalTorque_;
    return load;
}

void Vehicle::step(double dt, const VehicleInput& input, double drivenAxleTorque,
                   double reflectedDrivenInertia) {
    if (!(dt > 0) || !std::isfinite(dt)) throw std::invalid_argument("vehicle timestep must be positive and finite");
    if (!std::isfinite(drivenAxleTorque) || !std::isfinite(reflectedDrivenInertia)
        || reflectedDrivenInertia < 0)
        throw std::invalid_argument("invalid driven axle torque or reflected inertia");
    if (!std::isfinite(input.steer) || !std::isfinite(input.brake) || !std::isfinite(input.handbrake)
        || !std::isfinite(input.surfaceGrip) || !(input.surfaceGrip > 0))
        throw std::invalid_argument("invalid vehicle inputs");

    const double steer = std::clamp(input.steer, -1.0, 1.0) * config_.maxSteerAngle;
    const double brake = std::clamp(input.brake, 0.0, 1.0);
    const double handbrake = std::clamp(input.handbrake, 0.0, 1.0);
    const double speed = state_.speed();
    const double wheelbase = config_.wheelbase();

    // Quasi-static vertical loads from the previous step's body accelerations.
    double staticFront = config_.mass * gravity * config_.cgToRear / wheelbase;
    double staticRear = config_.mass * gravity * config_.cgToFront / wheelbase;
    const double longitudinalTransfer = config_.mass * state_.ax * config_.cgHeight / wheelbase;
    staticFront -= longitudinalTransfer;
    staticRear += longitudinalTransfer;
    const double downforce = 0.5 * config_.airDensity * config_.downforceArea * speed * speed;
    staticFront += downforce * config_.downforceFrontShare;
    staticRear += downforce * (1.0 - config_.downforceFrontShare);
    const double lateralTransfer = config_.mass * state_.ay * config_.cgHeight / config_.trackWidth;
    const double frontTransfer = lateralTransfer * config_.rollStiffnessFront;
    const double rearTransfer = lateralTransfer * (1.0 - config_.rollStiffnessFront);
    std::array<double, 4> normalLoad{
        std::max(minWheelLoad, 0.5 * (staticFront - frontTransfer)),
        std::max(minWheelLoad, 0.5 * (staticFront + frontTransfer)),
        std::max(minWheelLoad, 0.5 * (staticRear - rearTransfer)),
        std::max(minWheelLoad, 0.5 * (staticRear + rearTransfer)),
    };

    const std::array<double, 4> axleX{config_.cgToFront, config_.cgToFront, -config_.cgToRear, -config_.cgToRear};
    const std::array<double, 4> axleY{0.5 * config_.trackWidth, -0.5 * config_.trackWidth,
                                      0.5 * config_.trackWidth, -0.5 * config_.trackWidth};
    std::array<double, 4> longitudinalForce{};
    std::array<double, 4> lateralForce{};
    std::array<double, 4> bodyFx{};
    std::array<double, 4> bodyFy{};
    std::array<double, 4> tireTorque{};
    double totalFx = 0, totalFy = 0, yawMoment = 0;

    const double frontBrakeCapacity = brake * config_.maxBrakeTorque * config_.brakeBiasFront * 0.5;
    const double rearBrakeCapacity = brake * config_.maxBrakeTorque * (1.0 - config_.brakeBiasFront) * 0.5
                                   + handbrake * config_.handbrakeTorque * 0.5;
    for (int i = 0; i < 4; ++i) {
        const double delta = i < 2 ? steer : 0.0;
        const double cosine = std::cos(delta);
        const double sine = std::sin(delta);
        const double vxC = state_.vx - state_.yawRate * axleY[static_cast<std::size_t>(i)];
        const double vyC = state_.vy + state_.yawRate * axleX[static_cast<std::size_t>(i)];
        const double vLong = cosine * vxC + sine * vyC;
        const double vLat = -sine * vxC + cosine * vyC;
        const double reference = std::max(std::abs(vLong), config_.tire.lowSpeed);
        const double targetSlipRatio = (state_.wheelOmega[static_cast<std::size_t>(i)] * config_.tire.radius - vLong) / reference;
        const double targetSlipAngle = std::atan2(vLat, reference);
        const double speedForRelaxation = std::max(std::abs(vLong), config_.tire.lowSpeed);
        const double relaxationTime = config_.tire.relaxationLength / speedForRelaxation;
        const double factor = relaxationTime > 0
            ? 1.0 - std::exp(-dt / relaxationTime)
            : 1.0;
        auto& slipRatio = state_.slipRatio[static_cast<std::size_t>(i)];
        auto& slipAngle = state_.slipAngle[static_cast<std::size_t>(i)];
        slipRatio += (targetSlipRatio - slipRatio) * factor;
        slipAngle += (targetSlipAngle - slipAngle) * factor;

        const auto force = tireForces(config_.tire, normalLoad[static_cast<std::size_t>(i)], slipRatio,
                                      slipAngle, input.surfaceGrip);
        const double rollingResistance = tireRollingResistance(config_.tire,
            normalLoad[static_cast<std::size_t>(i)], vLong);
        const double forceLong = force.longitudinal + rollingResistance;
        const double forceLat = force.lateral;
        longitudinalForce[static_cast<std::size_t>(i)] = forceLong;
        lateralForce[static_cast<std::size_t>(i)] = forceLat;
        const double fxBody = cosine * forceLong - sine * forceLat;
        const double fyBody = sine * forceLong + cosine * forceLat;
        bodyFx[static_cast<std::size_t>(i)] = fxBody;
        bodyFy[static_cast<std::size_t>(i)] = fyBody;
        totalFx += fxBody;
        totalFy += fyBody;
        yawMoment += axleX[static_cast<std::size_t>(i)] * fyBody
                   - axleY[static_cast<std::size_t>(i)] * fxBody;
        tireTorque[static_cast<std::size_t>(i)] = -forceLong * config_.tire.radius;
    }

    const double dragFactor = 0.5 * config_.airDensity * config_.dragArea * speed;
    totalFx -= dragFactor * state_.vx;
    totalFy -= dragFactor * state_.vy;
    const double ax = totalFx / config_.mass;
    const double ay = totalFy / config_.mass;

    std::array<double, 4> brakeApplied{};
    for (int i = 0; i < 4; ++i) {
        const std::size_t index = static_cast<std::size_t>(i);
        const double drive = i >= rearLeft ? 0.5 * drivenAxleTorque : 0.0;
        const double inertia = config_.wheelInertia + (i >= rearLeft ? 0.5 * reflectedDrivenInertia : 0.0);
        const double capacity = i < 2 ? frontBrakeCapacity : rearBrakeCapacity;
        const double netTorque = drive + tireTorque[index];
        double omega = state_.wheelOmega[index];
        double next = omega;
        double applied = 0.0;
        if (std::abs(omega) < 1e-6) {
            if (std::abs(netTorque) <= capacity) {
                next = 0.0;
                applied = -netTorque;
            } else {
                const double direction = netTorque > 0 ? 1.0 : -1.0;
                next = omega + (netTorque - direction * capacity) / inertia * dt;
                applied = -direction * capacity;
            }
        } else {
            const double direction = omega > 0 ? 1.0 : -1.0;
            next = omega + (netTorque - direction * capacity) / inertia * dt;
            if ((omega > 0 && next < 0) || (omega < 0 && next > 0)) {
                next = 0.0;
                applied = -netTorque;
            } else {
                applied = -direction * capacity;
            }
        }
        state_.wheelOmega[index] = next;
        brakeApplied[index] = applied;
        state_.brakeTorque[index] = applied;
    }

    lastAxleExternalTorque_ = tireTorque[rearLeft] + tireTorque[rearRight]
                            + brakeApplied[rearLeft] + brakeApplied[rearRight];

    const double yawRate = state_.yawRate;
    const double nextVx = state_.vx + (ax + yawRate * state_.vy) * dt;
    const double nextVy = state_.vy + (ay - yawRate * state_.vx) * dt;
    const double nextYawRate = state_.yawRate + yawMoment / config_.yawInertia * dt;
    const double cosineYaw = std::cos(state_.yaw);
    const double sineYaw = std::sin(state_.yaw);
    state_.x += (cosineYaw * state_.vx - sineYaw * state_.vy) * dt;
    state_.y += (sineYaw * state_.vx + cosineYaw * state_.vy) * dt;
    state_.yaw += yawRate * dt;
    state_.vx = nextVx;
    state_.vy = nextVy;
    state_.yawRate = nextYawRate;
    state_.ax = ax;
    state_.ay = ay;
    state_.steerAngle = steer;
    for (int i = 0; i < 4; ++i) {
        const std::size_t index = static_cast<std::size_t>(i);
        state_.longitudinalForce[index] = longitudinalForce[index];
        state_.lateralForce[index] = lateralForce[index];
        state_.normalLoad[index] = normalLoad[index];
    }
    state_.time += dt;
}

} // namespace kinetra
