#include "kinetra/drive_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace kinetra {
namespace {

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

double clampInput(double value) {
    return std::clamp(std::isfinite(value) ? value : 0.0, -1.0, 1.0);
}

} // namespace

TrackConfig defaultTrackConfig() {
    TrackConfig track;
    track.width = 14.0;
    track.surfaceGrip = 1.0;
    track.offTrackGrip = 0.52;
    const double radius = 45.0;
    const double halfStraight = 70.0;
    const double y = -radius;
    constexpr double step = 4.0;
    // Bottom straight, heading +x.
    for (double x = -halfStraight; x <= halfStraight + 1e-9; x += step)
        track.centerline.push_back({x, y});
    // Right-hand 180-degree bend (counter-clockwise in world x/y).
    for (int i = 1; i < 36; ++i) {
        const double angle = -0.5 * pi + pi * i / 36.0;
        track.centerline.push_back({halfStraight + radius * std::cos(angle),
                                    radius * std::sin(angle)});
    }
    // Top straight, heading -x.
    for (double x = halfStraight - step; x >= -halfStraight - 1e-9; x -= step)
        track.centerline.push_back({x, -y});
    // Left-hand 180-degree bend back to the start point.
    for (int i = 1; i < 35; ++i) {
        const double angle = 0.5 * pi + pi * i / 36.0;
        track.centerline.push_back({-halfStraight + radius * std::cos(angle),
                                    radius * std::sin(angle)});
    }
    track.validate();
    return track;
}

DriveSession::DriveSession(EngineConfig engineConfig, DrivelineConfig drivelineConfig,
                           VehicleConfig vehicleConfig, TrackConfig trackConfig, DriveOptions options)
    : driveline_(drivelineConfig), vehicle_(vehicleConfig), track_(std::move(trackConfig)),
      lapTimer_(track_.length()), options_(options) {
    drivelineConfig.validate();
    vehicleConfig.validate();
    track_.config().validate();
    if (!(options_.shiftTime > 0 && options_.clutchEngageTime > 0 && options_.clutchReleaseTime > 0
          && options_.steeringSmoothing > 0 && options_.steeringAssistLimit > 0))
        throw std::invalid_argument("invalid drive options");
    engine_ = std::make_unique<Engine>(std::move(engineConfig));
    if (options_.threads > 0) engine_->setThreadCount(options_.threads);
    if (options_.cuda) engine_->setCuda(true);
    engine_->enableProfiling(true);
    reset();
}

void DriveSession::reset() {
    const auto start = track_.sample(0.0);
    const auto startSurface = track_.surface(start.x, start.y);
    VehicleState initial;
    initial.x = start.x;
    initial.y = start.y;
    initial.z = startSurface.height + vehicle_.config().cgHeight;
    initial.yaw = std::atan2(start.tangentY, start.tangentX);
    projection_ = track_.project(initial.x, initial.y);
    surfaceGrip_ = startSurface.grip;
    surfaceHeight_ = startSurface.height;
    surfaceSlopeX_ = -startSurface.normalX / startSurface.normalZ;
    surfaceSlopeY_ = -startSurface.normalY / startSurface.normalZ;
    surfaceRefX_ = initial.x;
    surfaceRefY_ = initial.y;
    vehicle_.reset(initial);
    lapTimer_.reset();
    lapTimer_.update(engine_->state().time, projection_.s, true);
    gear_ = 1;
    targetGear_ = 1;
    shiftTimer_ = 0;
    clutch_ = 0;
    steeringState_ = 0;
    throttleDemand_ = brakeDemand_ = steerDemand_ = 0;
    engineThrottleCommand_ = 0;
    previousEngineStep_ = 1e-5;
    trackTimer_ = 0;
    lastLapTime_ = 0;
    stallTimer_ = 0;
    starting_ = engine_->state().rpm() < 600;
    wrongWay_ = false;
    barrierContact_ = false;
    revMatchCut_ = false;
    drivelineOutput_ = {};
    drivelineWheels_ = {};
}

void DriveSession::updateTrack() {
    projection_ = track_.project(vehicle_.state().x, vehicle_.state().y);
    barrierContact_ = false;
    if (track_.beyondBarrier(projection_.lateral)) {
        const double sign = projection_.lateral >= 0 ? 1.0 : -1.0;
        // Inward normal: -sign * left(tangent) = sign * (tangentY, -tangentX).
        const double inwardX = sign * projection_.tangentY;
        const double inwardY = -sign * projection_.tangentX;
        const double penetration = projection_.distance - track_.barrierLimit();
        vehicle_.applyBarrierImpulse(inwardX, inwardY, penetration + 0.02);
        projection_ = track_.project(vehicle_.state().x, vehicle_.state().y);
        barrierContact_ = true;
    }
    const auto surface = track_.surface(vehicle_.state().x, vehicle_.state().y);
    surfaceGrip_ = surface.grip;
    surfaceHeight_ = surface.height;
    surfaceSlopeX_ = -surface.normalX / surface.normalZ;
    surfaceSlopeY_ = -surface.normalY / surface.normalZ;
    surfaceRefX_ = vehicle_.state().x;
    surfaceRefY_ = vehicle_.state().y;
    const bool valid = projection_.distance <= track_.width();
    const auto update = lapTimer_.update(engine_->state().time, projection_.s, valid);
    if (update.lapCompleted) lastLapTime_ = update.lapTime;
    wrongWay_ = update.wrongWay;
}

void DriveSession::updateTransmission(const DriverInput& input, bool shiftUp, bool shiftDown, double dt) {
    const double speed = vehicle_.state().speed();
    const double rpm = engine_->state().rpm();
    if (shiftTimer_ > 0) {
        shiftTimer_ -= dt;
        if (shiftTimer_ <= 0) {
            gear_ = targetGear_;
            shiftTimer_ = 0;
            revMatchCut_ = true;
        }
    } else {
        auto request = [&](int candidate) {
            if (candidate < -1 || candidate > driveline_.config().gearCount()) return;
            if (candidate == -1 && speed > 1.5 && gear_ >= 0) return;
            if (candidate == gear_) return;
            targetGear_ = candidate;
            shiftTimer_ = options_.shiftTime;
            revMatchCut_ = false;
        };
        if (shiftUp) request(gear_ + 1);
        else if (shiftDown) request(gear_ - 1);
        else if (options_.automaticShift && gear_ >= 1 && !revMatchCut_ && speed > 2.0
                 && clutch_ > 0.99 && drivelineOutput_.locked && std::abs(drivelineOutput_.slip) < 2.0) {
            if (rpm > 6200 && gear_ < driveline_.config().gearCount() && input.throttle > 0.15)
                request(gear_ + 1);
            else if (rpm < 1850 && gear_ > 1 && input.brake > 0.05)
                request(gear_ - 1);
            else if (rpm < 1100 && gear_ > 1)
                request(gear_ - 1);
            else if (gear_ > 1) {
                const double ratio = driveline_.config().totalRatio(gear_);
                const double minimumSpeed = 230.0 * vehicle_.config().tire.radius / std::abs(ratio);
                if (speed < minimumSpeed * 0.95) request(gear_ - 1);
            }
        }
    }
    if (revMatchCut_ && gear_ >= 1) {
        const double ratio = std::abs(driveline_.config().totalRatio(gear_));
        const double expectedRpm = speed / vehicle_.config().tire.radius * ratio * 60.0 / (2.0 * pi);
        if (shiftTimer_ > 0 || clutch_ > 0.95 || std::abs(rpm - expectedRpm) < 450.0)
            revMatchCut_ = false;
    }

    double desired = 0;
    if (shiftTimer_ > 0 || gear_ == 0) {
        desired = 0;
    } else if (!options_.automaticClutch) {
        desired = std::clamp(std::isfinite(input.clutch) ? input.clutch : 0.0, 0.0, 1.0);
    } else if (starting_ || rpm < 250) {
        desired = 0;
    } else if (speed < 1.5) {
        desired = std::clamp(engineThrottleCommand_ * 1.4, 0.0, 1.0);
        if (input.brake > 0.15) desired = 0;
    } else {
        desired = 1;
        if (engineThrottleCommand_ < 0.08 && rpm < engine_->config().idleRpm * 0.9)
            desired = 1;
    }
    {
        const double idle = engine_->config().idleRpm;
        if (rpm < idle * 0.75 && !starting_)
            desired = std::min(desired, std::clamp((rpm - idle * 0.45) / (idle * 0.3), 0.0, 1.0));
    }
    desired = std::clamp(desired, 0.0, 1.0);
    const double rate = desired > clutch_
        ? dt / options_.clutchEngageTime
        : dt / options_.clutchReleaseTime;
    clutch_ += std::clamp(desired - clutch_, -rate, rate);
    clutch_ = std::clamp(clutch_, 0.0, 1.0);
}

double DriveSession::advance(const DriverInput& input, double maxSimulationTime,
                             const std::function<void(const EngineState&)>& onEngineState) {
    if (!(maxSimulationTime >= 0) || !std::isfinite(maxSimulationTime))
        throw std::invalid_argument("simulation time must be finite and nonnegative");
    if (input.reset) reset();
    throttleDemand_ = std::clamp(std::isfinite(input.throttle) ? input.throttle : 0.0, 0.0, 1.0);
    brakeDemand_ = std::clamp(std::isfinite(input.brake) ? input.brake : 0.0, 0.0, 1.0);
    steerDemand_ = clampInput(input.steer);
    bool shiftUp = input.shiftUp;
    bool shiftDown = input.shiftDown;
    double advanced = 0;
    const double engineInertia = engine_->config().inertia + engine_->config().flywheel;

    while (advanced < maxSimulationTime - 1e-12) {
        const auto& state = engine_->state();
        const double rpm = state.rpm();

        if (!starting_ && engine_->state().rpm() < 120) {
            starting_ = true;
            clutch_ = 0;
        }
        if (starting_ && rpm > 650) starting_ = false;

        const double stepEstimate = std::clamp(previousEngineStep_, 1e-6, 1.0 / 30000.0);
        const double netEngineTorque = state.shaftTorque + state.starterTorque - state.brakeTorque;
        const auto loads = vehicle_.wheelLoads();
        std::array<double, 4> wheelOmega{}, wheelInertia{}, wheelLoad{};
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            wheelOmega[index] = loads[index].omega;
            wheelInertia[index] = loads[index].inertia;
            wheelLoad[index] = loads[index].externalTorque;
        }
        DriveInput driveInput;
        driveInput.clutch = clutch_;
        driveInput.gear = gear_;
        driveInput.brake = 0;
        drivelineWheels_ = driveline_.coupleWheels(state.omega, netEngineTorque, engineInertia,
                                                   wheelOmega, wheelInertia, wheelLoad,
                                                   driveInput, stepEstimate);
        drivelineOutput_ = drivelineWheels_.aggregate;

        Control control;
        control.throttle = throttleDemand_;
        if (options_.automaticShift && (shiftTimer_ > 0 || revMatchCut_)) control.throttle = 0.0;
        if (options_.tractionControl && gear_ > 0) {
            double spin = 0.0;
            int count = 0;
            const auto layout = driveline_.config().layout;
            for (int i = 0; i < 4; ++i) {
                const bool driven = layout == DriveLayout::allWheelDrive
                    || (layout == DriveLayout::frontWheelDrive && i < 2)
                    || (layout == DriveLayout::rearWheelDrive && i >= 2);
                if (!driven) continue;
                spin += vehicle_.state().slipRatio[static_cast<std::size_t>(i)];
                ++count;
            }
            spin = count > 0 ? spin / count : 0.0;
            if (spin > 0.18)
                control.throttle *= std::clamp(1.0 - (spin - 0.18) * 2.5, 0.25, 1.0);
        }
        engineThrottleCommand_ = control.throttle;
        control.brake = 0;
        control.ignition = input.ignition;
        control.starter = starting_ && input.ignition;
        control.drivelineTorque = drivelineOutput_.crankTorque;
        const double remaining = maxSimulationTime - advanced;
        const double dt = engine_->step(control, std::min(remaining, 1.0 / 30000.0));
        previousEngineStep_ = dt;
        if (onEngineState) onEngineState(engine_->state());

        const double updatedSpeed = vehicle_.state().speed();
        const double steerInput = steerDemand_;
        const double assist = std::min(1.0,
            options_.steeringAssistLimit * vehicle_.config().wheelbase()
            / std::max(25.0, updatedSpeed * updatedSpeed) / vehicle_.config().maxSteerAngle);
        const double steerTarget = steerInput * assist;
        steeringState_ += (steerTarget - steeringState_)
                        * (1.0 - std::exp(-dt / options_.steeringSmoothing));

        double brake = std::clamp(std::isfinite(input.brake) ? input.brake : 0.0, 0.0, 1.0);
        if (options_.antiLockBrakes && brake > 0 && updatedSpeed > 2.0) {
            double minimumSlip = 0;
            for (double slip : vehicle_.state().slipRatio) minimumSlip = std::min(minimumSlip, slip);
            if (minimumSlip < -0.10)
                brake *= std::clamp(1.0 - (-minimumSlip - 0.10) * 6.0, 0.05, 1.0);
        }
        const double handbrake = std::clamp(std::isfinite(input.handbrake) ? input.handbrake : 0.0, 0.0, 1.0);
        VehicleInput vehicleInput;
        vehicleInput.steer = steeringState_;
        vehicleInput.brake = brake;
        vehicleInput.handbrake = handbrake;
        vehicleInput.surfaceGrip = surfaceGrip_;
        vehicleInput.surfaceHeight = surfaceHeight_
            + surfaceSlopeX_ * (vehicle_.state().x - surfaceRefX_)
            + surfaceSlopeY_ * (vehicle_.state().y - surfaceRefY_);
        vehicleInput.surfaceSlopeX = surfaceSlopeX_;
        vehicleInput.surfaceSlopeY = surfaceSlopeY_;
        vehicle_.step(dt, vehicleInput, drivelineWheels_.wheelTorque, drivelineWheels_.reflectedInertia);

        trackTimer_ += dt;
        if (trackTimer_ >= 0.02) {
            trackTimer_ = 0;
            updateTrack();
        }
        updateTransmission(input, shiftUp, shiftDown, dt);
        shiftUp = shiftDown = false;
        advanced += dt;
    }
    return advanced;
}

DriveTelemetry DriveSession::telemetry() const {
    const auto& vehicle = vehicle_.state();
    const auto& engine = engine_->state();
    DriveTelemetry result;
    result.time = engine.time;
    result.speed = vehicle.speed();
    result.speedKmh = result.speed * 3.6;
    result.rpm = engine.rpm();
    result.throttle = throttleDemand_;
    result.brake = brakeDemand_;
    result.steer = steerDemand_;
    result.clutch = clutch_;
    result.lateral = projection_.lateral;
    result.trackDistance = projection_.distance;
    result.z = vehicle.z;
    result.roll = vehicle.roll;
    result.pitch = vehicle.pitch;
    for (int i = 0; i < 4; ++i) {
        const auto index = static_cast<std::size_t>(i);
        result.wheelSlipRatio[index] = vehicle.slipRatio[index];
        result.normalLoad[index] = vehicle.normalLoad[index];
        result.suspensionCompression[index] = vehicle.suspensionCompression[index];
        result.wheelOmega[index] = vehicle.wheelOmega[index];
        result.wheelLongitudinalForce[index] = vehicle.longitudinalForce[index];
        result.wheelLateralForce[index] = vehicle.lateralForce[index];
        result.wheelDriveTorque[index] = drivelineWheels_.wheelTorque[index];
    }
    result.gear = gear_;
    result.targetGear = targetGear_;
    result.shifting = shiftTimer_ > 0;
    result.offTrack = !track_.onTrack(projection_.lateral);
    result.wrongWay = wrongWay_;
    result.barrierContact = barrierContact_;
    result.engineRunning = engine.rpm() > 300;
    result.stalled = !starting_ && engine.rpm() < 120 && vehicle.speed() < 0.5;
    result.lapTime = lapTimer_.currentLapTime();
    result.bestLapTime = lapTimer_.bestLapTime();
    result.lastLapTime = lastLapTime_;
    result.laps = lapTimer_.lapCount();
    return result;
}

DriverInput autopilotInput(const DriveSession& session) {
    DriverInput input;
    const auto& state = session.vehicleState();
    const auto& track = session.track();
    const double speed = state.speed();
    const double lookahead = std::clamp(6.0 + 0.35 * speed, 6.0, 24.0);
    const auto target = track.sample(session.projection().s + lookahead);
    const double dx = target.x - state.x;
    const double dy = target.y - state.y;
    const double cosine = std::cos(state.yaw);
    const double sine = std::sin(state.yaw);
    const double forward = cosine * dx + sine * dy;
    const double left = -sine * dx + cosine * dy;
    const double desiredAngle = std::atan2(left, std::max(1.0, forward));
    input.steer = std::clamp(desiredAngle / session.vehicle().config().maxSteerAngle, -1.0, 1.0);

    double targetSpeed = 34.0;
    for (double distance : {0.0, 10.0, 20.0, 35.0, 55.0, 80.0}) {
        const double at = session.projection().s + distance;
        const auto before = track.sample(at - 6.0);
        const auto after = track.sample(at + 6.0);
        const double cross = std::abs(before.tangentX * after.tangentY - before.tangentY * after.tangentX);
        const double dot = before.tangentX * after.tangentX + before.tangentY * after.tangentY;
        const double curvature = std::atan2(cross, dot) / 12.0;
        const double cornerSpeed = curvature > 1e-5
            ? std::min(34.0, std::sqrt(4.2 / curvature))
            : 34.0;
        const double allowed = std::sqrt(cornerSpeed * cornerSpeed + 2.0 * 6.0 * distance);
        targetSpeed = std::min(targetSpeed, allowed);
    }
    targetSpeed = std::clamp(targetSpeed, 9.0, 34.0);
    if (speed < targetSpeed - 0.5) input.throttle = 0.85;
    else if (speed < targetSpeed) input.throttle = 0.35;
    if (speed > targetSpeed + 1.5) input.brake = std::min(1.0, (speed - targetSpeed) / 6.0);
    else if (speed > targetSpeed + 0.3) input.brake = 0.15;
    return input;
}

} // namespace kinetra
