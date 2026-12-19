#include "kinetra/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace kinetra {
namespace {

constexpr double gravity = 9.81;

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

Vec3 cornerLocal(const VehicleConfig& config, int wheel) {
    const double x = wheel < 2 ? config.cgToFront : -config.cgToRear;
    const double y = (wheel == frontLeft || wheel == rearLeft)
        ? 0.5 * config.trackWidth : -0.5 * config.trackWidth;
    return {x, y, 0.0};
}

void syncEuler(VehicleState& state) {
    const auto& q = state.orientation;
    state.roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    state.pitch = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
    state.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

} // namespace

void VehicleConfig::validate() const {
    requireFinite(mass, "vehicle mass");
    requireFinite(yawInertia, "vehicle yaw inertia");
    requireFinite(rollInertia, "vehicle roll inertia");
    requireFinite(pitchInertia, "vehicle pitch inertia");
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
    requireFinite(unsprungMass, "unsprung mass");
    requireFinite(suspensionStiffnessFront, "front suspension stiffness");
    requireFinite(suspensionStiffnessRear, "rear suspension stiffness");
    requireFinite(suspensionDampingFront, "front suspension damping");
    requireFinite(suspensionDampingRear, "rear suspension damping");
    requireFinite(damperCompressionFraction, "damper compression fraction");
    requireFinite(damperBlowoffVelocity, "damper blow-off velocity");
    requireFinite(damperBlowoffFactor, "damper blow-off factor");
    requireFinite(bumpStopDamping, "bump stop damping");
    requireFinite(reboundStopDamping, "rebound stop damping");
    requireFinite(antiRollStiffnessFront, "front anti-roll stiffness");
    requireFinite(antiRollStiffnessRear, "rear anti-roll stiffness");
    requireFinite(tireVerticalStiffness, "tire vertical stiffness");
    requireFinite(tireVerticalDamping, "tire vertical damping");
    requireFinite(maxSuspensionCompression, "suspension compression travel");
    requireFinite(maxSuspensionRebound, "suspension rebound travel");
    requireFinite(bumpStopStiffness, "bump stop stiffness");
    requireFinite(reboundStopStiffness, "rebound stop stiffness");
    requireFinite(suspensionCamberGain, "suspension camber gain");
    requireFinite(bumpSteerGain, "bump steer gain");
    if (!(mass > 0 && yawInertia > 0 && rollInertia > 0 && pitchInertia > 0))
        throw std::invalid_argument("vehicle mass and inertias must be positive");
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
    if (!(unsprungMass >= 0 && unsprungMass * 4.0 < mass))
        throw std::invalid_argument("unsprung masses must leave a positive sprung mass");
    if (!(suspensionStiffnessFront > 0 && suspensionStiffnessRear > 0
          && suspensionDampingFront > 0 && suspensionDampingRear > 0))
        throw std::invalid_argument("suspension stiffness and damping must be positive");
    if (!(damperCompressionFraction >= 0.0 && damperCompressionFraction <= 1.0))
        throw std::invalid_argument("damper compression fraction must be in [0, 1]");
    if (!(damperBlowoffVelocity >= 0.0 && damperBlowoffFactor > 0.0 && damperBlowoffFactor <= 1.0))
        throw std::invalid_argument("damper blow-off parameters out of range");
    if (!(bumpStopDamping >= 0.0 && reboundStopDamping >= 0.0))
        throw std::invalid_argument("stop damping must be nonnegative");
    if (!(antiRollStiffnessFront >= 0 && antiRollStiffnessRear >= 0))
        throw std::invalid_argument("anti-roll stiffness must be nonnegative");
    if (!(tireVerticalStiffness > 0 && tireVerticalDamping >= 0))
        throw std::invalid_argument("tire vertical parameters out of range");
    if (!(maxSuspensionCompression > 0 && maxSuspensionRebound > 0
          && bumpStopStiffness >= 0 && reboundStopStiffness >= 0))
        throw std::invalid_argument("suspension travel or stop parameters out of range");
    if (!(suspensionCamberGain >= 0 && bumpSteerGain >= 0))
        throw std::invalid_argument("suspension kinematic gains must be nonnegative");
    tire.validate();
}

Vehicle::Vehicle(VehicleConfig config, VehicleState initial) : config_(std::move(config)) {
    config_.validate();
    const double front = config_.sprungMass() * gravity * config_.frontShare() * 0.5;
    const double rear = config_.sprungMass() * gravity * (1.0 - config_.frontShare()) * 0.5;
    for (int i = 0; i < 4; ++i) {
        staticCornerSuspensionForce_[static_cast<std::size_t>(i)] = i < 2 ? front : rear;
        const double staticTireLoad = staticCornerSuspensionForce_[static_cast<std::size_t>(i)]
                                    + config_.unsprungMass * gravity;
        const double staticTireDeflection = staticTireLoad / config_.tireVerticalStiffness;
        const double staticWheelHeight = config_.tire.radius - staticTireDeflection;
        staticSuspensionDistance_[static_cast<std::size_t>(i)] = config_.cgHeight - staticWheelHeight;
    }
    reset(initial);
}

void Vehicle::reset(VehicleState initial) {
    state_ = initial;
    const bool identity = std::abs(initial.orientation.w - 1.0) < 1e-12
        && std::abs(initial.orientation.x) < 1e-12
        && std::abs(initial.orientation.y) < 1e-12
        && std::abs(initial.orientation.z) < 1e-12;
    if (identity && (initial.roll != 0 || initial.pitch != 0 || initial.yaw != 0))
        state_.orientation = Quat::fromEuler(initial.roll, initial.pitch, initial.yaw);
    state_.orientation = state_.orientation.normalized();
    if (std::abs(state_.z) < 1e-12) state_.z = config_.cgHeight;
    state_.rollRate = initial.rollRate;
    state_.pitchRate = initial.pitchRate;
    state_.yawRate = initial.yawRate;
    // Body-frame linear velocity is the public state representation; step()
    // reconstructs world velocity through the orientation quaternion.
    state_.vx = initial.vx;
    state_.vy = initial.vy;
    state_.vz = initial.vz;
    const double groundOffset = state_.z - config_.cgHeight;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        const double staticTireLoad = staticCornerSuspensionForce_[index] + config_.unsprungMass * gravity;
        const double staticWheelHeight = config_.tire.radius - staticTireLoad / config_.tireVerticalStiffness;
        state_.wheelHeight[index] = staticWheelHeight + groundOffset;
        state_.wheelVerticalVelocity[index] = 0.0;
        state_.suspensionCompression[index] = 0.0;
        state_.suspensionForce[index] = staticCornerSuspensionForce_[index];
        state_.normalLoad[index] = staticTireLoad;
        state_.longitudinalForce[index] = 0.0;
        state_.lateralForce[index] = 0.0;
        state_.brakeTorque[index] = 0.0;
        state_.camber[index] = 0.0;
        state_.wheelSteerAngle[index] = 0.0;
        lastWheelExternalTorque_[index] = 0.0;
    }
    syncEuler(state_);
}

Vehicle::AxleLoad Vehicle::drivenAxleLoad() const {
    AxleLoad load;
    load.omega = state_.drivenAxleOmega();
    load.inertia = 2.0 * config_.wheelInertia;
    load.externalTorque = lastWheelExternalTorque_[rearLeft] + lastWheelExternalTorque_[rearRight];
    return load;
}

std::array<Vehicle::WheelLoad, 4> Vehicle::wheelLoads() const {
    std::array<WheelLoad, 4> loads{};
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        loads[index] = {state_.wheelOmega[index], config_.wheelInertia, lastWheelExternalTorque_[index]};
    }
    return loads;
}

void Vehicle::applyBarrierImpulse(double inwardNormalX, double inwardNormalY, double penetration,
                                  double restitution, double friction) {
    requireFinite(inwardNormalX, "barrier normal x");
    requireFinite(inwardNormalY, "barrier normal y");
    requireFinite(penetration, "barrier penetration");
    requireFinite(restitution, "barrier restitution");
    requireFinite(friction, "barrier friction");
    if (!(restitution >= 0 && restitution <= 1) || !(friction >= 0 && friction <= 1) || penetration < 0)
        throw std::invalid_argument("invalid barrier impulse parameters");
    const double magnitude = std::hypot(inwardNormalX, inwardNormalY);
    if (!(magnitude > 1e-9)) throw std::invalid_argument("barrier normal must be nonzero");
    const double nx = inwardNormalX / magnitude;
    const double ny = inwardNormalY / magnitude;
    state_.x += nx * penetration;
    state_.y += ny * penetration;
    const Vec3 worldVelocity = state_.orientation.rotate({state_.vx, state_.vy, state_.vz});
    const double normalVelocity = worldVelocity.x * nx + worldVelocity.y * ny;
    if (normalVelocity < 0.0) {
        const double tx = -ny, ty = nx;
        const double tangentVelocity = worldVelocity.x * tx + worldVelocity.y * ty;
        const double nextNormal = -restitution * normalVelocity;
        const double nextTangent = (1.0 - friction) * tangentVelocity;
        const Vec3 nextWorld{
            tx * nextTangent + nx * nextNormal,
            ty * nextTangent + ny * nextNormal,
            worldVelocity.z * 0.98,
        };
        const Vec3 bodyVelocity = state_.orientation.inverseRotate(nextWorld);
        state_.vx = bodyVelocity.x;
        state_.vy = bodyVelocity.y;
        state_.vz = bodyVelocity.z;
        state_.yawRate *= 0.92;
    }
}

void Vehicle::applyStandstillHold(double maxSpeed) {
    requireFinite(maxSpeed, "standstill hold speed");
    if (!(maxSpeed >= 0)) throw std::invalid_argument("standstill hold speed must be nonnegative");
    const Vec3 worldVelocity = state_.orientation.rotate({state_.vx, state_.vy, state_.vz});
    if (std::hypot(worldVelocity.x, worldVelocity.y) > maxSpeed) return;
    const Vec3 heldWorld{0.0, 0.0, worldVelocity.z};
    const Vec3 bodyVelocity = state_.orientation.inverseRotate(heldWorld);
    state_.vx = bodyVelocity.x;
    state_.vy = bodyVelocity.y;
    state_.vz = bodyVelocity.z;
    state_.yawRate = 0.0;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        state_.wheelOmega[index] = 0.0;
        state_.slipRatio[index] = 0.0;
        state_.slipAngle[index] = 0.0;
    }
}

void Vehicle::step(double dt, const VehicleInput& input, double drivenAxleTorque,
                   double reflectedDrivenInertia) {
    if (!std::isfinite(drivenAxleTorque) || !std::isfinite(reflectedDrivenInertia)
        || reflectedDrivenInertia < 0)
        throw std::invalid_argument("invalid driven axle torque or reflected inertia");
    std::array<double, 4> drive{};
    std::array<double, 4> reflected{};
    drive[rearLeft] = 0.5 * drivenAxleTorque;
    drive[rearRight] = 0.5 * drivenAxleTorque;
    reflected[rearLeft] = 0.5 * reflectedDrivenInertia;
    reflected[rearRight] = 0.5 * reflectedDrivenInertia;
    step(dt, input, drive, reflected);
}

void Vehicle::step(double dt, const VehicleInput& input,
                   const std::array<double, 4>& wheelDriveTorque,
                   const std::array<double, 4>& reflectedWheelInertia) {
    if (!(dt > 0) || !std::isfinite(dt)) throw std::invalid_argument("vehicle timestep must be positive and finite");
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        if (!std::isfinite(wheelDriveTorque[index]) || !std::isfinite(reflectedWheelInertia[index])
            || reflectedWheelInertia[index] < 0)
            throw std::invalid_argument("invalid wheel drive torque or reflected inertia");
        if (!std::isfinite(input.escBrakeTorque[index]) || input.escBrakeTorque[index] < 0)
            throw std::invalid_argument("invalid stability-control brake torque");
    }
    if (!std::isfinite(input.steer) || !std::isfinite(input.brake) || !std::isfinite(input.handbrake)
        || !std::isfinite(input.surfaceGrip) || !(input.surfaceGrip > 0)
        || !std::isfinite(input.surfaceHeight) || !std::isfinite(input.surfaceSlopeX)
        || !std::isfinite(input.surfaceSlopeY))
        throw std::invalid_argument("invalid vehicle inputs");
    if (!(std::abs(input.surfaceSlopeX) < 1.5 && std::abs(input.surfaceSlopeY) < 1.5))
        throw std::invalid_argument("vehicle surface slope out of range");

    const double steer = std::clamp(input.steer, -1.0, 1.0) * config_.maxSteerAngle;
    // Ackermann front-axle geometry: the steering demand is the equivalent
    // centre/bicycle angle; the inner wheel receives a larger angle and the
    // outer wheel a smaller one so both traces share the turn centre.
    double steerFrontLeft = steer;
    double steerFrontRight = steer;
    if (std::abs(steer) > 1e-12) {
        const double wheelbase = config_.wheelbase();
        const double halfTrack = 0.5 * config_.trackWidth;
        const double tanSteer = std::tan(steer);
        const double safeTan = std::copysign(
            std::min(std::abs(tanSteer), 0.98 * wheelbase / std::max(halfTrack, 1e-6)), tanSteer);
        steerFrontLeft = std::atan(wheelbase * safeTan / std::max(wheelbase - halfTrack * safeTan, 0.25 * wheelbase));
        steerFrontRight = std::atan(wheelbase * safeTan / std::max(wheelbase + halfTrack * safeTan, 0.25 * wheelbase));
    }
    const double brake = std::clamp(input.brake, 0.0, 1.0);
    const double handbrake = std::clamp(input.handbrake, 0.0, 1.0);
    const double sprungMass = config_.sprungMass();
    const double unsprungMass = config_.unsprungMass;

    const Vec3 position{state_.x, state_.y, state_.z};
    const Quat orientation = state_.orientation;
    const Vec3 worldVelocity = orientation.rotate({state_.vx, state_.vy, state_.vz});
    const Vec3 omegaBody{state_.rollRate, state_.pitchRate, state_.yawRate};
    const Vec3 omegaWorld = orientation.rotate(omegaBody);

    const Vec3 surfaceNormal = normalized(Vec3{-input.surfaceSlopeX, -input.surfaceSlopeY, 1.0});
    const Vec3 worldUp{0, 0, 1};
    const Vec3 bodyForward = orientation.rotate({1, 0, 0});
    const Vec3 baseTangent = normalized(bodyForward - surfaceNormal * dot(bodyForward, surfaceNormal));
    const Vec3 wheelUp = orientation.rotate({0, 0, 1});

    std::array<Vec3, 4> mountPosition{};
    std::array<Vec3, 4> mountArm{};
    std::array<double, 4> groundHeight{};
    std::array<double, 4> rawCompression{};
    std::array<double, 4> compressionRate{};
    std::array<double, 4> suspensionTravel{};
    std::array<double, 4> suspensionForce{};
    std::array<double, 4> wheelAccelZ{};
    std::array<Vec3, 4> contactPoint{};
    std::array<double, 4> longitudinalForce{};
    std::array<double, 4> lateralForce{};
    std::array<double, 4> normalLoad{};
    std::array<double, 4> tireTorque{};

    Vec3 totalForce{0, 0, -sprungMass * gravity};
    Vec3 totalTorque{};
    const double frontStiffness = config_.suspensionStiffnessFront;
    const double rearStiffness = config_.suspensionStiffnessRear;
    const double frontDamping = config_.suspensionDampingFront;
    const double rearDamping = config_.suspensionDampingRear;

    // Suspenion geometry, spring/damper/anti-roll forces and wheel vertical DOF.
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        const Vec3 local = cornerLocal(config_, i);
        mountPosition[index] = position + orientation.rotate(local);
        mountArm[index] = mountPosition[index] - position;
        const Vec3 mountVelocity = worldVelocity + cross(omegaWorld, mountArm[index]);
        groundHeight[index] = input.surfaceHeight
            + input.surfaceSlopeX * (mountPosition[index].x - state_.x)
            + input.surfaceSlopeY * (mountPosition[index].y - state_.y);
        rawCompression[index] = staticSuspensionDistance_[index]
            - (mountPosition[index].z - state_.wheelHeight[index]);
        compressionRate[index] = state_.wheelVerticalVelocity[index] - mountVelocity.z;

        const double travel = std::clamp(rawCompression[index],
            -config_.maxSuspensionRebound, config_.maxSuspensionCompression);
        suspensionTravel[index] = travel;
        const double stiffness = i < 2 ? frontStiffness : rearStiffness;
        const double damping = i < 2 ? frontDamping : rearDamping;
        double damperForce = damping * compressionRate[index];
        if (config_.damperCompressionFraction != 0.5 || config_.damperBlowoffVelocity > 0.0) {
            const double gain = compressionRate[index] >= 0.0
                ? 2.0 * config_.damperCompressionFraction
                : 2.0 * (1.0 - config_.damperCompressionFraction);
            double damperRate = compressionRate[index];
            if (config_.damperBlowoffVelocity > 0.0) {
                const double speed = std::abs(damperRate);
                if (speed > config_.damperBlowoffVelocity) {
                    damperRate = std::copysign(
                        config_.damperBlowoffVelocity
                            + (speed - config_.damperBlowoffVelocity) * config_.damperBlowoffFactor,
                        damperRate);
                }
            }
            damperForce = damping * gain * damperRate;
        }
        double force = staticCornerSuspensionForce_[index] + stiffness * travel + damperForce;
        if (rawCompression[index] > config_.maxSuspensionCompression) {
            const double penetration = rawCompression[index] - config_.maxSuspensionCompression;
            const double stopForce = std::max(0.0,
                config_.bumpStopStiffness * penetration
                + config_.bumpStopDamping * compressionRate[index]);
            force += stopForce;
        }
        if (rawCompression[index] < -config_.maxSuspensionRebound) {
            const double penetration = -config_.maxSuspensionRebound - rawCompression[index];
            const double stopForce = std::max(0.0,
                config_.reboundStopStiffness * penetration
                - config_.reboundStopDamping * compressionRate[index]);
            force -= stopForce;
        }
        suspensionForce[index] = force;
    }
    // Anti-roll bars act on the clamped suspension travel so the ARB cannot
    // build unbounded force once a corner is resting on its bump/rebound stop.
    const double frontArb = config_.antiRollStiffnessFront
        * (suspensionTravel[frontLeft] - suspensionTravel[frontRight]);
    const double rearArb = config_.antiRollStiffnessRear
        * (suspensionTravel[rearLeft] - suspensionTravel[rearRight]);
    suspensionForce[frontLeft] += frontArb;
    suspensionForce[frontRight] -= frontArb;
    suspensionForce[rearLeft] += rearArb;
    suspensionForce[rearRight] -= rearArb;

    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        const Vec3 suspensionWorld{0, 0, suspensionForce[index]};
        totalForce += suspensionWorld;
        totalTorque += cross(mountArm[index], suspensionWorld);
    }

    // Tire vertical contact, combined-slip tire forces and chassis reactions.
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        const double groundZ = groundHeight[index];
        const double tireCompression = config_.tire.radius - (state_.wheelHeight[index] - groundZ);
        double normalForce = 0.0;
        if (tireCompression > 0) {
            // Keep the vertical contact-spring force (k*compression + c*rate)
            // along world z; on a banked/graded plane the physical normal force
            // is scaled by 1/normalZ so its vertical component still equals the
            // vertical contact spring force and its horizontal component equals
            // verticalLoad * slope, producing real grade/banking gravity coupling.
            const double verticalNormalZ = std::max(surfaceNormal.z, 0.1);
            const double normalRate = -state_.wheelVerticalVelocity[index];
            normalForce = std::max(0.0, (config_.tireVerticalStiffness * tireCompression
                                         + config_.tireVerticalDamping * normalRate)
                                        / verticalNormalZ);
        }
        normalLoad[index] = normalForce;

        const double sideSign = (i == frontLeft || i == rearLeft) ? 1.0 : -1.0;
        const double toeAngle = -sideSign * config_.bumpSteerGain * rawCompression[index];
        const double frontSteer = i == frontLeft ? steerFrontLeft : i == frontRight ? steerFrontRight : 0.0;
        const double wheelSteer = frontSteer + toeAngle;
        state_.wheelSteerAngle[index] = wheelSteer;
        const Vec3 heading = Quat::fromAxisAngle(surfaceNormal, wheelSteer).rotate(baseTangent);
        const Vec3 lateralDirection = normalized(cross(surfaceNormal, heading));
        contactPoint[index] = {mountPosition[index].x, mountPosition[index].y, groundZ};
        const Vec3 contactArm = contactPoint[index] - position;
        const Vec3 contactVelocity = worldVelocity + cross(omegaWorld, contactArm);
        const double vLong = dot(contactVelocity, heading);
        const double vLat = dot(contactVelocity, lateralDirection);
        const double contactSpeed = std::hypot(vLong, vLat);
        // Longitudinal slip uses its own longitudinal reference (preserving
        // straight/low-speed behavior). Slip angle uses a low-speed-regularized
        // lateral/longitudinal ratio that approaches +/-pi/2 in a pure lateral
        // slide, and relaxation uses total contact speed so high side slip at
        // vLong ~ 0 relaxes at L / |v| instead of L / lowSpeed.
        const double longitudinalReference = std::max(std::abs(vLong), config_.tire.lowSpeed);
        const double slipAngleLongitudinal = std::abs(vLong)
            + config_.tire.lowSpeed * std::exp(-contactSpeed / config_.tire.lowSpeed);
        const double relaxationReference = std::max(contactSpeed, config_.tire.lowSpeed);
        const double targetSlipRatio = (state_.wheelOmega[index] * config_.tire.radius - vLong)
            / longitudinalReference;
        const double targetSlipAngle = std::atan2(vLat, slipAngleLongitudinal);
        const double relaxationTime = config_.tire.relaxationLength / relaxationReference;
        const double factor = relaxationTime > 0 ? 1.0 - std::exp(-dt / relaxationTime) : 1.0;
        auto& slipRatio = state_.slipRatio[index];
        auto& slipAngle = state_.slipAngle[index];
        slipRatio += (targetSlipRatio - slipRatio) * factor;
        slipAngle += (targetSlipAngle - slipAngle) * factor;
        const double bodyCamber = std::asin(std::clamp(dot(wheelUp, lateralDirection), -0.6, 0.6));
        // Suspension compression adds inward camber (top leans toward the car
        // centreline on both sides), a reduced-order kinematic camber curve.
        const double camber = std::clamp(
            bodyCamber - sideSign * config_.suspensionCamberGain * rawCompression[index], -0.6, 0.6);
        state_.camber[index] = camber;

        const auto force = tireForces(config_.tire, normalForce, slipRatio, slipAngle,
                                      input.surfaceGrip, camber);
        const double rollingResistance = tireRollingResistance(config_.tire, normalForce, vLong);
        const double frictionLong = force.longitudinal + rollingResistance;
        const double frictionLat = force.lateral;
        longitudinalForce[index] = frictionLong;
        lateralForce[index] = frictionLat;
        tireTorque[index] = -frictionLong * config_.tire.radius;

        const Vec3 tireForceWorld = heading * frictionLong
                                  + lateralDirection * frictionLat
                                  + surfaceNormal * normalForce;
        // Vertical tire loads are carried to the chassis through the vertical
        // suspension model; horizontal tire reactions act at the contact patch.
        const Vec3 chassisForce{tireForceWorld.x, tireForceWorld.y, 0.0};
        totalForce += chassisForce;
        totalTorque += cross(contactArm, chassisForce);

        // All tire contact force components (normal + tangential friction)
        // act on the unsprung vertical DOF; on flat ground the friction terms
        // have zero vertical component so legacy behavior is unchanged.
        wheelAccelZ[index] = (tireForceWorld.z - unsprungMass * gravity - suspensionForce[index]) / unsprungMass;
    }

    // Aerodynamics and wheel-spin/brake dynamics.
    const double worldSpeed = length(worldVelocity);
    if (config_.dragArea > 0 && worldSpeed > 1e-9) {
        totalForce += worldVelocity * (-0.5 * config_.airDensity * config_.dragArea * worldSpeed);
    }
    if (config_.downforceArea > 0 && worldSpeed > 1e-9) {
        const double downforce = 0.5 * config_.airDensity * config_.downforceArea * worldSpeed * worldSpeed;
        const Vec3 frontAeroArm = orientation.rotate({config_.cgToFront, 0, 0});
        const Vec3 rearAeroArm = orientation.rotate({-config_.cgToRear, 0, 0});
        const Vec3 frontForce{0, 0, -downforce * config_.downforceFrontShare};
        const Vec3 rearForce{0, 0, -downforce * (1.0 - config_.downforceFrontShare)};
        totalForce += frontForce + rearForce;
        totalTorque += cross(frontAeroArm, frontForce) + cross(rearAeroArm, rearForce);
    }

    const std::array<double, 4> brakeCapacity{
        brake * config_.maxBrakeTorque * config_.brakeBiasFront * 0.5,
        brake * config_.maxBrakeTorque * config_.brakeBiasFront * 0.5,
        brake * config_.maxBrakeTorque * (1.0 - config_.brakeBiasFront) * 0.5
            + handbrake * config_.handbrakeTorque * 0.5,
        brake * config_.maxBrakeTorque * (1.0 - config_.brakeBiasFront) * 0.5
            + handbrake * config_.handbrakeTorque * 0.5,
    };
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        const double drive = wheelDriveTorque[index];
        const double inertia = config_.wheelInertia + reflectedWheelInertia[index];
        const double capacity = brakeCapacity[index] + input.escBrakeTorque[index];
        const double netTorque = drive + tireTorque[index];
        const double omega = state_.wheelOmega[index];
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
        state_.brakeTorque[index] = applied;
        lastWheelExternalTorque_[index] = tireTorque[index] + applied;
    }

    // Rigid-body integration (semi-implicit Euler, orientation via quaternion).
    const Vec3 worldAcceleration = totalForce / sprungMass;
    Vec3 worldV = worldVelocity + worldAcceleration * dt;
    Vec3 newPosition = position + worldV * dt;
    const Vec3 torqueBody = orientation.inverseRotate(totalTorque);
    const Vec3 angularMomentum{
        config_.rollInertia * omegaBody.x,
        config_.pitchInertia * omegaBody.y,
        config_.yawInertia * omegaBody.z,
    };
    const Vec3 gyroscopic = cross(omegaBody, angularMomentum);
    const Vec3 omegaDot{
        (torqueBody.x - gyroscopic.x) / config_.rollInertia,
        (torqueBody.y - gyroscopic.y) / config_.pitchInertia,
        (torqueBody.z - gyroscopic.z) / config_.yawInertia,
    };
    Vec3 newOmega = omegaBody + omegaDot * dt;
    const Quat omegaQuat{0.0, newOmega.x, newOmega.y, newOmega.z};
    Quat newOrientation = (orientation + (orientation * omegaQuat) * (0.5 * dt)).normalized();

    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        state_.wheelVerticalVelocity[index] += wheelAccelZ[index] * dt;
        state_.wheelHeight[index] += state_.wheelVerticalVelocity[index] * dt;
        state_.suspensionCompression[index] = rawCompression[index];
        state_.suspensionForce[index] = suspensionForce[index];
        state_.longitudinalForce[index] = longitudinalForce[index];
        state_.lateralForce[index] = lateralForce[index];
        state_.normalLoad[index] = normalLoad[index];
    }

    state_.orientation = newOrientation;
    state_.x = newPosition.x;
    state_.y = newPosition.y;
    state_.z = newPosition.z;
    const Vec3 bodyVelocity = newOrientation.inverseRotate(worldV);
    state_.vx = bodyVelocity.x;
    state_.vy = bodyVelocity.y;
    state_.vz = bodyVelocity.z;
    state_.rollRate = newOmega.x;
    state_.pitchRate = newOmega.y;
    state_.yawRate = newOmega.z;
    const Vec3 gravityForce{0, 0, -sprungMass * gravity};
    const Vec3 specificBody = newOrientation.inverseRotate(totalForce - gravityForce) / sprungMass;
    state_.ax = specificBody.x;
    state_.ay = specificBody.y;
    state_.steerAngle = steer;
    state_.time += dt;
    syncEuler(state_);
}

} // namespace kinetra
