#include "kinetra/config.hpp"
#include "kinetra/drive_session.hpp"
#include "kinetra/driveline.hpp"
#include "kinetra/gamepad_input.hpp"
#include "kinetra/keyboard_input.hpp"
#include "kinetra/math.hpp"
#include "kinetra/presets.hpp"
#include "kinetra/replay.hpp"
#include "kinetra/steering.hpp"
#include "kinetra/tire.hpp"
#include "kinetra/track.hpp"
#include "kinetra/vehicle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

using namespace kinetra;

constexpr double pi = 3.141592653589793238462643383279502884;
constexpr double degrees = pi / 180.0;
int checksFailed = 0;

void check(bool pass, const char* message) {
    if (!pass) ++checksFailed;
    std::cout << (pass ? "[PASS] " : "[FAIL] ") << message << '\n';
}

void metric(const char* label, double value) {
    std::cout << label << " = " << std::setprecision(10) << value << '\n';
}

VehicleState movingState(const VehicleConfig& config, double speed) {
    VehicleState state;
    state.vx = speed;
    for (int i = 0; i < 4; ++i)
        state.wheelOmega[static_cast<std::size_t>(i)] = speed / config.tire.radius;
    return state;
}

struct ControllerHarnessResult {
    double finalSpeed{}, finalVx{}, finalVy{}, finalYawRate{}, finalYaw{};
    double maxFrontSlip{}, maxAbsYawRate{}, maxAbsRoll{}, maxAbsLateralAccel{};
    double finalFrontSlip{}, finalLateralLimit{}, finalYawTarget{}, finalSteeringTrim{};
    double finalSteerAngle{};
    bool finite{true};
};

ControllerHarnessResult runControllerVehicle(const VehicleConfig& config,
                                             const SteeringOptions& options,
                                             double targetSpeed, double duration,
                                             double (*steerProfile)(double time),
                                             bool holdSpeed,
                                             const std::function<void(double, VehicleInput&)>& customize = {}) {
    Vehicle vehicle(config, movingState(config, targetSpeed));
    SteeringController controller(options);
    ControllerHarnessResult result;
    constexpr double dt = 0.001;
    const int steps = static_cast<int>(std::llround(duration / dt));
    for (int step = 0; step < steps; ++step) {
        const double t = step * dt;
        const auto& state = vehicle.state();
        SteeringControllerInput steeringInput;
        steeringInput.dt = dt;
        steeringInput.steerInput = steerProfile(t);
        steeringInput.speed = state.speed();
        steeringInput.vx = state.vx;
        steeringInput.longitudinalAccel = state.ax;
        steeringInput.yawRate = state.yawRate;
        steeringInput.frontSlipAngle = std::max(std::abs(state.slipAngle[frontLeft]),
                                                std::abs(state.slipAngle[frontRight]));
        steeringInput.nominalCapacity = lateralGripCapacity(config, state, 1.0);
        steeringInput.surfaceCapacity = steeringInput.nominalCapacity;
        steeringInput.maxSteerAngle = config.maxSteerAngle;
        steeringInput.wheelbase = config.wheelbase();
        steeringInput.peakSlipAngle = config.tire.peakSlipAngle;
        const auto& output = controller.update(steeringInput);
        VehicleInput input;
        input.steer = output.steerCommand;
        input.surfaceGrip = 1.0;
        if (customize) customize(t, input);
        double torque = 0.0;
        if (holdSpeed) {
            const double accel = std::clamp(1.5 * (targetSpeed - state.vx), -4.0, 4.0);
            torque = accel * config.sprungMass() * config.tire.radius;
        }
        vehicle.step(dt, input, torque);
        const auto& next = vehicle.state();
        const double frontSlip = std::max(std::abs(next.slipAngle[frontLeft]),
                                          std::abs(next.slipAngle[frontRight]));
        result.maxFrontSlip = std::max(result.maxFrontSlip, frontSlip);
        result.maxAbsYawRate = std::max(result.maxAbsYawRate, std::abs(next.yawRate));
        result.maxAbsRoll = std::max(result.maxAbsRoll, std::abs(next.roll));
        result.maxAbsLateralAccel = std::max(result.maxAbsLateralAccel, std::abs(next.ay));
        result.finite = result.finite && std::isfinite(next.vx) && std::isfinite(next.vy)
            && std::isfinite(next.z) && std::isfinite(next.yawRate) && std::isfinite(next.roll);
        result.finalFrontSlip = frontSlip;
        result.finalLateralLimit = output.lateralLimit;
        result.finalYawTarget = output.yawRateTarget;
        result.finalSteeringTrim = output.steeringTrim;
        result.finalSteerAngle = next.steerAngle;
    }
    const auto& state = vehicle.state();
    result.finalSpeed = state.speed();
    result.finalVx = state.vx;
    result.finalVy = state.vy;
    result.finalYawRate = state.yawRate;
    result.finalYaw = state.yaw;
    return result;
}

void tireModelTests() {
    TireConfig tire;
    tire.validate();
    const double load = 4000.0;
    const double peakForce = tire.peakFriction * load;

    // Tightened shape validation: C must stay in (1, 2] so the shaped force
    // reaches one peak and then falls monotonically without sign reversal.
    bool rejectedLowC = false, rejectedHighC = false, rejectedZeroB = false, rejectedBadE = false;
    try { TireConfig bad = tire; bad.shapeC = 0.9; bad.validate(); }
    catch (const std::invalid_argument&) { rejectedLowC = true; }
    try { TireConfig bad = tire; bad.shapeC = 2.01; bad.validate(); }
    catch (const std::invalid_argument&) { rejectedHighC = true; }
    try { TireConfig bad = tire; bad.shapeB = 0.0; bad.validate(); }
    catch (const std::invalid_argument&) { rejectedZeroB = true; }
    try { TireConfig bad = tire; bad.shapeE = 1.0; bad.validate(); }
    catch (const std::invalid_argument&) { rejectedBadE = true; }
    check(rejectedLowC && rejectedHighC && rejectedZeroB && rejectedBadE,
          "tire validation rejects shape C outside (1,2], zero B and E=1");
    TireConfig limitShape = tire;
    limitShape.shapeC = 2.0;
    limitShape.validate();

    // Pure lateral slip sweep: peak near peakSlipAngle and gradual post-peak falloff.
    double lateralPeakForce = 0.0, lateralPeakAngle = 0.0;
    bool lateralSignStable = true, lateralFinite = true;
    for (int i = 1; i <= 500; ++i) {
        const double angle = 1.25 * static_cast<double>(i) / 500.0;
        const auto force = tireForces(tire, load, 0.0, angle);
        lateralFinite = lateralFinite && std::isfinite(force.lateral) && std::isfinite(force.magnitude);
        lateralSignStable = lateralSignStable && force.lateral <= 0.0 && std::abs(force.longitudinal) < 1e-9;
        if (-force.lateral > lateralPeakForce) {
            lateralPeakForce = -force.lateral;
            lateralPeakAngle = angle;
        }
    }
    const auto postPeak = tireForces(tire, load, 0.0, 0.45);
    const auto deepSlide = tireForces(tire, load, 0.0, 1.0);
    metric("tire pure lateral peak angle rad", lateralPeakAngle);
    metric("tire pure lateral peak force fraction", lateralPeakForce / peakForce);
    metric("tire pure lateral force fraction at 0.45 rad", -postPeak.lateral / peakForce);
    metric("tire pure lateral force fraction at 1.0 rad", -deepSlide.lateral / peakForce);
    check(lateralFinite && lateralSignStable
          && std::abs(lateralPeakAngle - tire.peakSlipAngle) < 0.04
          && lateralPeakForce > 0.98 * peakForce && lateralPeakForce < 1.02 * peakForce
          && -postPeak.lateral < 0.90 * lateralPeakForce
          && -deepSlide.lateral > 0.5 * peakForce
          && -deepSlide.lateral < -postPeak.lateral,
          "pure lateral slip sweep peaks near 0.14 rad with gradual non-reversing falloff");

    // Pure longitudinal slip sweep: peak near peakSlipRatio with no sign reversal.
    double longitudinalPeakForce = 0.0, longitudinalPeakRatio = 0.0;
    bool longitudinalSignStable = true, longitudinalFinite = true;
    for (int i = 1; i <= 500; ++i) {
        const double kappa = 1.5 * static_cast<double>(i) / 500.0;
        const auto force = tireForces(tire, load, kappa, 0.0);
        longitudinalFinite = longitudinalFinite && std::isfinite(force.longitudinal);
        longitudinalSignStable = longitudinalSignStable && force.longitudinal >= 0.0
            && std::abs(force.lateral) < 1e-9;
        if (force.longitudinal > longitudinalPeakForce) {
            longitudinalPeakForce = force.longitudinal;
            longitudinalPeakRatio = kappa;
        }
    }
    const auto postSpin = tireForces(tire, load, 0.40, 0.0);
    const auto deepSpin = tireForces(tire, load, 1.0, 0.0);
    metric("tire pure longitudinal peak ratio", longitudinalPeakRatio);
    metric("tire pure longitudinal peak force fraction", longitudinalPeakForce / peakForce);
    metric("tire pure longitudinal force fraction at 0.40", postSpin.longitudinal / peakForce);
    metric("tire pure longitudinal force fraction at 1.0", deepSpin.longitudinal / peakForce);
    check(longitudinalFinite && longitudinalSignStable
          && std::abs(longitudinalPeakRatio - tire.peakSlipRatio) < 0.03
          && longitudinalPeakForce > 0.98 * peakForce && longitudinalPeakForce < 1.02 * peakForce
          && postSpin.longitudinal < 0.92 * longitudinalPeakForce
          && deepSpin.longitudinal > 0.5 * peakForce
          && deepSpin.longitudinal < postSpin.longitudinal,
          "pure longitudinal slip sweep peaks near 0.12 with gradual non-reversing falloff");

    // Combined-slip friction circle: components oppose slip, magnitude stays
    // bounded by the peak friction circle and direction matches the normalized
    // slip vector.
    bool combinedSigns = true, combinedBound = true, combinedDirection = true, combinedSymmetric = true;
    double maxCombinedFraction = 0.0;
    const std::array<double, 6> ratios{-0.24, -0.12, -0.06, 0.06, 0.12, 0.24};
    const std::array<double, 6> angles{-0.30, -0.14, -0.07, 0.07, 0.14, 0.30};
    for (double kappa : ratios) {
        for (double alpha : angles) {
            const auto force = tireForces(tire, load, kappa, alpha);
            const auto mirrored = tireForces(tire, load, -kappa, -alpha);
            const double normalizedRatio = kappa / tire.peakSlipRatio;
            const double normalizedAngle = -std::tan(alpha) / std::tan(tire.peakSlipAngle);
            const double norm = std::hypot(normalizedRatio, normalizedAngle);
            const double alignment = (force.longitudinal * normalizedRatio
                + force.lateral * normalizedAngle) / std::max(1e-12, force.magnitude * norm);
            combinedSigns = combinedSigns && ((kappa > 0) == (force.longitudinal > 0))
                && ((alpha > 0) == (force.lateral < 0));
            combinedBound = combinedBound && force.magnitude <= peakForce * 1.001
                && force.magnitude >= 0.0 && std::isfinite(force.magnitude);
            combinedDirection = combinedDirection && alignment > 0.999999;
            combinedSymmetric = combinedSymmetric
                && std::abs(force.magnitude - mirrored.magnitude) < 1e-9;
            maxCombinedFraction = std::max(maxCombinedFraction, force.magnitude / peakForce);
        }
    }
    metric("tire combined-slip max force fraction of peak", maxCombinedFraction);
    check(combinedSigns && combinedBound && combinedDirection && combinedSymmetric,
          "combined-slip force obeys friction circle, direction and symmetry");

    // Large-slip sign-inversion guard including C=2.0 boundary.
    bool largeSlipStable = true;
    for (const TireConfig& cfg : {tire, limitShape}) {
        for (double kappa : {1e4, -1e4}) {
            const auto force = tireForces(cfg, load, kappa, 0.0);
            largeSlipStable = largeSlipStable && std::isfinite(force.magnitude)
                && force.magnitude >= 0.0 && force.magnitude <= peakForce * 1.001
                && ((kappa > 0) ? force.longitudinal >= 0.0 : force.longitudinal <= 0.0);
        }
        for (double alpha : {1.25, -1.25}) {
            const auto force = tireForces(cfg, load, 0.0, alpha);
            largeSlipStable = largeSlipStable && std::isfinite(force.magnitude)
                && force.magnitude >= 0.0 && force.magnitude <= peakForce * 1.001
                && ((alpha > 0) ? force.lateral <= 0.0 : force.lateral >= 0.0);
        }
    }
    check(largeSlipStable, "tire shape coefficients do not reverse force at extreme slip");
}

void lowSpeedTireReferenceTests() {
    VehicleConfig config;
    config.dragArea = 0.0;
    config.downforceArea = 0.0;
    config.tire.rollingResistance = 0.0;
    config.validate();
    const double dt = 1e-3;

    {
        // Straight rolling behavior: small slip angle, normal longitudinal slip.
        VehicleState state = movingState(config, 20.0);
        Vehicle vehicle(config, state);
        vehicle.step(1e-6, {}, 0.0);
        const auto& s = vehicle.state();
        metric("tire reference straight slip angle rad", std::abs(s.slipAngle[frontLeft]));
        check(std::abs(s.slipAngle[frontLeft]) < 1e-6
              && std::abs(s.slipRatio[frontLeft]) < 1e-4
              && std::isfinite(s.longitudinalForce[frontLeft]),
              "straight rolling preserves near-zero slip angle and small slip ratio");
    }
    {
        // Pure lateral slide: vLong ~ 0, vLat = 10 m/s. Target slip angle is
        // near +/-pi/2 and relaxation uses total speed L/|v| = 0.05 s.
        VehicleState state;
        state.vy = 10.0;
        Vehicle vehicle(config, state);
        double alphaAt005 = 0.0;
        for (int step = 0; step < 50; ++step) vehicle.step(dt, {}, 0.0);
        alphaAt005 = vehicle.state().slipAngle[frontLeft];
        const double vLatAt005 = vehicle.state().vy;
        const double targetAt005 = std::atan2(std::abs(vehicle.state().vy),
            std::abs(vehicle.state().vx) + config.tire.lowSpeed
                * std::exp(-std::hypot(vehicle.state().vx, vehicle.state().vy) / config.tire.lowSpeed));
        metric("tire reference pure lateral slip angle at 0.05 s rad", alphaAt005);
        metric("tire reference pure lateral target at 0.05 s rad", targetAt005);
        metric("tire reference pure lateral lateral velocity at 0.05 s m/s", vLatAt005);
        check(std::abs(alphaAt005) > 0.55 * targetAt005 && alphaAt005 > 0.6
              && alphaAt005 < 1.05 * targetAt005,
              "pure lateral slide develops near-90-degree slip angle quickly");
        for (int step = 0; step < 200; ++step) vehicle.step(dt, {}, 0.0);
        const auto& late = vehicle.state();
        metric("tire reference pure lateral slip angle at 0.25 s rad", late.slipAngle[frontLeft]);
        metric("tire reference pure lateral force N", late.lateralForce[frontLeft]);
        check(std::abs(late.slipAngle[frontLeft]) > 1.3
              && late.lateralForce[frontLeft] < -0.1 * config.tire.peakFriction * 4000.0,
              "pure lateral slide reaches saturated slip angle and opposing lateral force");
    }
    {
        // Pure spin at low/zero ground speed: longitudinal slip ratio grows
        // against the low-speed longitudinal reference and saturates positively.
        VehicleState state;
        for (int i = 0; i < 4; ++i)
            state.wheelOmega[static_cast<std::size_t>(i)] = 100.0;
        Vehicle vehicle(config, state);
        for (int step = 0; step < 20; ++step) vehicle.step(dt, {}, 0.0);
        const auto& s = vehicle.state();
        metric("tire reference spin slip ratio at 0.02 s", s.slipRatio[rearLeft]);
        metric("tire reference spin longitudinal force N", s.longitudinalForce[rearLeft]);
        check(s.slipRatio[rearLeft] > 1.0 && s.longitudinalForce[rearLeft] > 500.0
              && s.longitudinalForce[rearLeft] < config.tire.peakFriction * 4000.0 * 1.02
              && std::isfinite(s.slipRatio[rearLeft]),
              "spin at rest produces positive saturated longitudinal slip and force");
    }
    {
        // Low-speed combined slip is regularized and finite.
        VehicleState state = movingState(config, 0.3);
        state.vy = 0.05;
        Vehicle vehicle(config, state);
        for (int step = 0; step < 200; ++step) vehicle.step(dt, {0.0, 0.0, 0.0}, 0.0);
        const auto& s = vehicle.state();
        metric("tire reference low-speed slip angle rad", s.slipAngle[frontLeft]);
        metric("tire reference low-speed slip ratio", s.slipRatio[frontLeft]);
        check(std::isfinite(s.slipAngle[frontLeft]) && std::isfinite(s.slipRatio[frontLeft])
              && std::abs(s.slipAngle[frontLeft]) < 0.25
              && std::abs(s.slipRatio[frontLeft]) < 0.5
              && std::isfinite(s.vx) && std::isfinite(s.vy),
              "low-speed combined slip stays regularized and finite");
    }
    {
        // Combined high speed slip: relaxation uses total contact speed while
        // slip angle follows atan2(vLat, |vLong|). Keep wheel speed nearly
        // fixed with a very large wheel inertia so tire slip relaxes to the
        // requested combined ratio/angle targets.
        VehicleConfig combinedConfig = config;
        combinedConfig.wheelInertia = 1e6;
        VehicleState state = movingState(combinedConfig, 10.0);
        state.vy = 1.5;
        for (int i = 0; i < 4; ++i)
            state.wheelOmega[static_cast<std::size_t>(i)] = 12.0;
        Vehicle vehicle(combinedConfig, state);
        for (int step = 0; step < 50; ++step) vehicle.step(dt, {}, 0.0);
        const auto& s = vehicle.state();
        const double expectedAlpha = std::atan2(1.5, 10.0);
        metric("tire reference combined slip angle at 0.05 s rad", s.slipAngle[frontLeft]);
        metric("tire reference combined expected alpha rad", expectedAlpha);
        metric("tire reference combined slip ratio at 0.05 s", s.slipRatio[frontLeft]);
        check(s.slipAngle[frontLeft] > 0.5 * expectedAlpha
              && s.slipAngle[frontLeft] < 1.2 * expectedAlpha
              && s.slipRatio[frontLeft] < -0.1
              && std::isfinite(s.longitudinalForce[frontLeft])
              && std::isfinite(s.lateralForce[frontLeft]),
              "combined high-speed slip angle/slip ratio relax consistently");
    }
}

void steeringMassAndControllerTests() {
    VehicleConfig config;
    Vehicle resting(config);
    const auto& state = resting.state();
    double forceSum = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double load = std::max(0.0, state.normalLoad[static_cast<std::size_t>(i)]);
        const double loadRatio = std::clamp(load / config.tire.loadReference, 0.05, 3.0);
        const double loadScale = std::clamp(1.0 - config.tire.loadSensitivity * (loadRatio - 1.0), 0.35, 1.35);
        forceSum += config.tire.peakFriction * loadScale * load;
    }
    const double capacity = lateralGripCapacity(config, state, 1.0);
    metric("steering lateral capacity on sprung mass m/s2", capacity);
    metric("steering lateral capacity if total mass m/s2", forceSum / config.mass);
    check(std::abs(capacity - forceSum / config.sprungMass()) < 1e-12
          && capacity > forceSum / config.mass * 1.05
          && std::abs(lateralGripCapacity(config, state, 0.5) - 0.5 * capacity) < 1e-12,
          "lateral grip capacity uses the same sprung mass basis as vehicle acceleration");

    // Steering option validation and JSON override conversion.
    bool invalidOptionsRejected = true;
    const std::array<SteeringOptions, 9> invalidOptions = [] {
        std::array<SteeringOptions, 9> bad{};
        bad[0].smoothing = 0.0;
        bad[1].assistLimit = 0.0;
        bad[2].gripMargin = 0.0;
        bad[3].gripMargin = 1.01;
        bad[4].understeerGradient = 0.02;
        bad[5].yawRateGain = -0.1;
        bad[6].yawIntegralGain = -0.1;
        bad[7].yawTrimLimit = 0.6;
        bad[8].smoothing = std::numeric_limits<double>::quiet_NaN();
        return bad;
    }();
    for (const auto& bad : invalidOptions) {
        try { bad.validate(); invalidOptionsRejected = false; }
        catch (const std::invalid_argument&) {}
    }
    check(invalidOptionsRejected, "invalid steering options are rejected");
    SteeringOptions rawOptions;
    rawOptions.raw = true;
    rawOptions.gripMargin = 0.85;
    rawOptions.smoothing = 0.03;
    rawOptions.validate();
    DriveOptions flat;
    applySteeringOptions(flat, rawOptions);
    const SteeringOptions roundTrip = steeringOptionsFrom(flat);
    check(roundTrip.raw && roundTrip.gripMargin == 0.85 && roundTrip.smoothing == 0.03
          && roundTrip.assistLimit == rawOptions.assistLimit
          && roundTrip.yawRateAssist == rawOptions.yawRateAssist,
          "steering options convert to and from DriveOptions");
    SteeringOverrides overrides;
    overrides.raw = false;
    overrides.gripMargin = 0.77;
    overrides.yawRateAssist = false;
    SteeringOptions target;
    overrides.applyTo(target);
    check(!target.raw && target.gripMargin == 0.77 && !target.yawRateAssist
          && target.assistLimit == SteeringOptions{}.assistLimit,
          "steering overrides apply only explicit fields");

    // Controller lateral limit and target equations.
    const double v = 20.0;
    const auto baseInput = [&](double speed, double vx, double steer, double dt) {
        SteeringControllerInput input;
        input.dt = dt;
        input.steerInput = steer;
        input.speed = speed;
        input.vx = vx;
        input.longitudinalAccel = 0.0;
        input.yawRate = 0.0;
        input.frontSlipAngle = 0.0;
        input.nominalCapacity = capacity;
        input.surfaceCapacity = capacity;
        input.maxSteerAngle = config.maxSteerAngle;
        input.wheelbase = config.wheelbase();
        input.peakSlipAngle = config.tire.peakSlipAngle;
        return input;
    };
    SteeringController controller;
    const auto out = controller.update(baseInput(v, v, 0.5, 0.01));
    const double expectedLimit = std::min(SteeringOptions{}.assistLimit,
                                           capacity * SteeringOptions{}.gripMargin);
    metric("steering assist lateral limit m/s2", out.lateralLimit);
    metric("steering assist expected 0.92 capacity limit m/s2", expectedLimit);
    check(std::abs(out.lateralLimit - expectedLimit) < 1e-12
          && out.lateralLimit < SteeringOptions{}.assistLimit
          && out.feedforward > 0.0 && out.yawRateTarget > 0.0
          && std::abs(out.lateralLimit / capacity - SteeringOptions{}.gripMargin) < 1e-12,
          "steering lateral limit equals configured grip margin of tire capacity");
    SteeringOptions marginOptions;
    marginOptions.gripMargin = 0.80;
    SteeringController marginController(marginOptions);
    const auto marginOut = marginController.update(baseInput(v, v, 0.5, 0.01));
    check(std::abs(marginOut.lateralLimit - capacity * 0.80) < 1e-12,
          "steering grip margin option scales lateral target");
    SteeringOptions limitedOptions;
    limitedOptions.assistLimit = 4.0;
    SteeringController limitedController(limitedOptions);
    const auto limitedOut = limitedController.update(baseInput(v, v, 0.5, 0.01));
    check(limitedOut.lateralLimit == 4.0, "steering assist limit caps lateral target");

    // Off-track/ice separation: yaw target and lateral limit use current
    // surface capacity, but feedforward authority stays on nominal grip so
    // grass/run-off still permits lock/countersteer and the integrator does
    // not fight the surface.
    SteeringController trackController;
    const auto onTrack = trackController.update(baseInput(v, v, 0.6, 0.01));
    SteeringController iceController;
    auto iceInput = baseInput(v, v, 0.6, 0.01);
    iceInput.surfaceCapacity = 0.35 * capacity;
    const auto ice = iceController.update(iceInput);
    metric("steering off-track lateral limit fraction", ice.lateralLimit / onTrack.lateralLimit);
    metric("steering off-track yaw target fraction", ice.yawRateTarget / onTrack.yawRateTarget);
    metric("steering off-track feedforward equality", std::abs(ice.feedforward - onTrack.feedforward));
    check(std::abs(ice.lateralLimit / onTrack.lateralLimit - 0.35) < 1e-9
          && std::abs(ice.yawRateTarget / onTrack.yawRateTarget - 0.35) < 1e-9
          && std::abs(ice.feedforward - onTrack.feedforward) < 1e-12
          && std::abs(ice.steeringTrim) <= SteeringOptions{}.yawTrimLimit + 1e-12,
          "off-track target uses surface grip while feedforward keeps nominal authority");
    for (int i = 0; i < 500; ++i) {
        auto sustained = iceInput;
        sustained.yawRate = 0.0;
        sustained.steerInput = 1.0;
        const auto iceState = iceController.update(sustained);
        if (std::abs(iceState.steeringTrim) > SteeringOptions{}.yawTrimLimit + 1e-12
            || std::abs(iceState.yawIntegral) > SteeringOptions{}.yawTrimLimit / SteeringOptions{}.yawIntegralGain + 1e-9)
            check(false, "off-track integrator remains bounded");
    }
    iceInput.steerInput = 0.0;
    iceInput.surfaceCapacity = capacity;
    const auto recovered = iceController.update(iceInput);
    metric("steering off-track recovery trim rad", recovered.steeringTrim);
    metric("steering off-track recovery yaw target rad/s", recovered.yawRateTarget);
    check(std::abs(recovered.steeringTrim) <= SteeringOptions{}.yawTrimLimit + 1e-12
          && recovered.yawRateTarget == 0.0 && recovered.yawAssistBlend == 1.0,
          "steering recovers after off-track/ice grip returns");

    // Outer steering saturation anti-windup: at low speed full steer gives
    // feedforward = 1, so positive yaw error must not wind the integrator.
    SteeringController antiWindup;
    for (int i = 0; i < 400; ++i) {
        auto input = baseInput(2.0, 2.0, 1.0, 0.005);
        const auto stateOut = antiWindup.update(input);
        if (stateOut.yawIntegral != 0.0)
            check(false, "outer steering clamp prevents yaw integrator windup");
    }
    const auto clampedOut = antiWindup.output();
    metric("steering outer clamp integral rad", clampedOut.yawIntegral);
    metric("steering outer clamp command", clampedOut.steerCommand);
    check(std::abs(clampedOut.yawIntegral) < 1e-12
          && std::abs(clampedOut.yawRateTarget) > 0.1
          && clampedOut.steerCommand > 0.9,
          "outer steering clamp freezes yaw integral when command is at full lock");

    // Inner trim saturation, full-lock release and step/sinusoidal closed-loop
    // stability against a simple first-order yaw plant.
    SteeringController releaseController;
    double yaw = 0.0;
    double peakTrim = 0.0;
    for (int i = 0; i < 300; ++i) {
        auto input = baseInput(20.0, 20.0, 1.0, 0.005);
        input.yawRate = yaw;
        const auto stateOut = releaseController.update(input);
        peakTrim = std::max(peakTrim, std::abs(stateOut.steeringTrim));
        const double steerAngle = stateOut.feedforward * config.maxSteerAngle + stateOut.steeringTrim;
        yaw += (2.0 * steerAngle - 2.0 * yaw) * 0.005;
        if (std::abs(stateOut.yawIntegral) > SteeringOptions{}.yawTrimLimit / SteeringOptions{}.yawIntegralGain + 1e-9)
            check(false, "inner trim saturation bounds yaw integral");
    }
    const double yawBeforeRelease = yaw;
    const double peakTrimBeforeRelease = peakTrim;
    for (int i = 0; i < 1200; ++i) {
        auto input = baseInput(20.0, 20.0, 0.0, 0.005);
        input.yawRate = yaw;
        const auto stateOut = releaseController.update(input);
        const double steerAngle = stateOut.feedforward * config.maxSteerAngle + stateOut.steeringTrim;
        yaw += (2.0 * steerAngle - 2.0 * yaw) * 0.005;
    }
    metric("steering release peak yaw rate rad/s", yawBeforeRelease);
    metric("steering release peak trim rad", peakTrimBeforeRelease);
    metric("steering release residual yaw rate rad/s", yaw);
    metric("steering release residual trim rad", releaseController.output().steeringTrim);
    check(std::abs(yawBeforeRelease) > 0.05
          && peakTrimBeforeRelease <= SteeringOptions{}.yawTrimLimit + 1e-12
          && std::abs(yaw) < 0.05
          && std::abs(releaseController.output().steeringTrim) < 0.05,
          "yaw-rate steering unwinds and settles after full-lock release");

    SteeringController stepController;
    yaw = 0.0;
    double maxStepTrim = 0.0, maxStepYaw = 0.0;
    bool stepFinite = true;
    for (int i = 0; i < 1200; ++i) {
        const double t = i * 0.005;
        const double steer = t < 0.5 ? 0.0 : (t < 3.0 ? 0.8 : 0.0);
        auto input = baseInput(20.0, 20.0, steer, 0.005);
        input.yawRate = yaw;
        const auto stateOut = stepController.update(input);
        maxStepTrim = std::max(maxStepTrim, std::abs(stateOut.steeringTrim));
        const double steerAngle = stateOut.feedforward * config.maxSteerAngle + stateOut.steeringTrim;
        yaw += (2.0 * steerAngle - 2.0 * yaw) * 0.005;
        maxStepYaw = std::max(maxStepYaw, std::abs(yaw));
        stepFinite = stepFinite && std::isfinite(yaw) && std::isfinite(stateOut.steerCommand);
    }
    metric("steering step closed-loop peak trim rad", maxStepTrim);
    metric("steering step closed-loop peak yaw rad/s", maxStepYaw);
    check(stepFinite && maxStepTrim <= SteeringOptions{}.yawTrimLimit + 1e-12
          && maxStepYaw < 5.0 && std::abs(yaw) < 0.2,
          "step steering closed-loop yaw response is bounded and settles");

    SteeringController sineController;
    yaw = 0.0;
    double maxSineYawError = 0.0, maxSineTrim = 0.0;
    bool sineFinite = true;
    for (int i = 0; i < 2400; ++i) {
        const double t = i * 0.005;
        const double steer = 0.5 * std::sin(2.0 * pi * 0.5 * t);
        auto input = baseInput(20.0, 20.0, steer, 0.005);
        input.yawRate = yaw;
        const auto stateOut = sineController.update(input);
        const double steerAngle = stateOut.feedforward * config.maxSteerAngle + stateOut.steeringTrim;
        yaw += (2.0 * steerAngle - 2.0 * yaw) * 0.005;
        maxSineYawError = std::max(maxSineYawError, std::abs(stateOut.yawRateTarget - yaw));
        maxSineTrim = std::max(maxSineTrim, std::abs(stateOut.steeringTrim));
        sineFinite = sineFinite && std::isfinite(yaw) && std::isfinite(stateOut.steerCommand);
    }
    metric("steering sinusoidal max yaw error rad/s", maxSineYawError);
    metric("steering sinusoidal max trim rad", maxSineTrim);
    check(sineFinite && maxSineTrim <= SteeringOptions{}.yawTrimLimit + 1e-12
          && maxSineYawError < 2.0,
          "sinusoidal steering remains bounded and finite");

    // Reverse and low-speed continuity around the old vx=1 m/s switch.
    SteeringController reverseController;
    auto reverseInput = baseInput(2.0, -2.0, 0.5, 0.01);
    const auto reverseOut = reverseController.update(reverseInput);
    metric("steering reverse yaw target rad/s", reverseOut.yawRateTarget);
    metric("steering reverse integral rad", reverseOut.yawIntegral);
    check(reverseOut.yawRateTarget == 0.0 && reverseOut.yawIntegral == 0.0
          && reverseOut.steerCommand > 0.1 && std::abs(reverseOut.lateralLimit) > 1.0,
          "reverse keeps steering feedforward without yaw assist target");
    SteeringController crossA, crossB;
    auto inputA = baseInput(1.0, 0.99, 1.0, 0.001);
    auto inputB = baseInput(1.0, 1.01, 1.0, 0.001);
    inputA.yawRate = 0.0;
    inputB.yawRate = 0.0;
    const auto outA = crossA.update(inputA);
    const auto outB = crossB.update(inputB);
    metric("steering vx=0.99 yaw target rad/s", outA.yawRateTarget);
    metric("steering vx=1.01 yaw target rad/s", outB.yawRateTarget);
    check(std::abs(outB.yawRateTarget - outA.yawRateTarget) < 0.02,
          "yaw-rate target is continuous across vx=1 m/s");
    SteeringController parking;
    double parkingCommand = 0.0;
    for (int i = 0; i < 200; ++i)
        parkingCommand = parking.update(baseInput(0.5, 0.5, 1.0, 0.01)).steerCommand;
    metric("steering low-speed parking command", parkingCommand);
    check(parkingCommand > 0.9, "low-speed parking retains full steering lock");

    // Raw/direct steering mode: linear mapping, no auto-countersteer/limits,
    // opt-in only.
    SteeringOptions rawMode;
    rawMode.raw = true;
    SteeringController rawController(rawMode);
    SteeringController assistController;
    double rawCommand = 0.0;
    for (int i = 0; i < 200; ++i)
        rawCommand = rawController.update(baseInput(20.0, 20.0, 0.25, 0.01)).steerCommand;
    const auto assistOut = assistController.update(baseInput(20.0, 20.0, 0.25, 0.01));
    const auto rawOut = rawController.output();
    metric("steering raw command at 0.25 input", rawCommand);
    metric("steering assisted command at 0.25 input", assistOut.steerCommand);
    metric("steering raw yaw target rad/s", rawOut.yawRateTarget);
    metric("steering raw trim rad", rawOut.steeringTrim);
    check(std::abs(rawCommand - 0.25) < 1e-9 && rawOut.yawRateTarget == 0.0
          && rawOut.steeringTrim == 0.0 && rawOut.yawIntegral == 0.0
          && rawCommand > 2.0 * assistOut.steerCommand
          && rawOut.lateralLimit <= capacity * SteeringOptions{}.gripMargin + 1e-9,
          "raw steering maps directly to wheel angle without assist or countersteer");
    check(assistOut.yawRateTarget > 0.0 && assistOut.feedforward < 0.25,
          "default assisted steering remains speed-sensitive and yaw-targeted");
}

void trackSurfaceTests(const std::filesystem::path& configsDir) {
    TrackConfig grade;
    grade.width = 12.0;
    grade.surfaceGrip = 1.0;
    grade.offTrackGrip = 0.45;
    // Dense points along the first side keep a true constant grade/banking
    // region for the test while the far corners close the loop.
    grade.centerline = {
        {0.0, 0.0, 0.0, 0.0},
    };
    for (int i = 1; i <= 9; ++i) {
        const double f = static_cast<double>(i) / 10.0;
        grade.centerline.push_back({10.0 * i, 0.0, 5.0 * f, 0.10 * f});
    }
    grade.centerline.push_back({100.0, 0.0, 5.0, 0.10});
    grade.centerline.push_back({100.0, 100.0, 5.0, 0.10});
    grade.centerline.push_back({0.0, 100.0, 0.0, 0.0});
    grade.validate();
    Track track(grade);
    const auto center = track.sample(50.0);
    metric("grade track sample tangent z", center.tangentZ);
    const auto sMid = track.surface(50.0, 0.0);
    const auto sMid2 = track.surface(70.0, 0.0);
    const double gradeLong = center.tangentZ * std::sqrt(1.0 + 0.05 * 0.05);
    metric("grade track longitudinal grade", gradeLong);
    metric("grade track height change 20 m", sMid2.height - sMid.height);
    metric("grade track normal x/y/z", sMid.normalX);
    metric("grade track normal y", sMid.normalY);
    const double expectedGrade = 5.0 / 100.0;
    check(std::abs(sMid2.height - sMid.height - expectedGrade * 20.0) < 1e-4
          && std::abs(gradeLong - expectedGrade) < 1e-3
          && sMid.normalX < -0.02 && sMid.normalY < -0.04 && sMid.normalZ < 0.999
          && std::abs(std::sqrt(sMid.normalX * sMid.normalX + sMid.normalY * sMid.normalY
                                + sMid.normalZ * sMid.normalZ) - 1.0) < 1e-12,
          "track surface height/normal include longitudinal grade and banking");
    const auto left = track.surface(50.0, 3.0);
    const auto right = track.surface(50.0, -3.0);
    check(std::abs((left.height - right.height) - 6.0 * std::tan(sMid.banking)) < 1e-9
          && left.grip == grade.surfaceGrip && right.grip == grade.surfaceGrip,
          "banked height cross-slope matches tan(banking)*lateral offset");
    const auto off = track.surface(50.0, 8.0);
    check(off.grip == grade.offTrackGrip, "off-track grip transition remains exact");
    const auto flat = defaultTrackConfig();
    Track flatTrack(flat);
    const auto flatSurface = flatTrack.surface(flatTrack.sample(0.0).x, flatTrack.sample(0.0).y);
    check(flatSurface.height == 0.0 && flatSurface.normalZ == 1.0
          && flatSurface.normalX == 0.0 && flatSurface.normalY == 0.0
          && flatSurface.grip == flat.surfaceGrip,
          "flat oval surface behavior is unchanged");

    // GP elevation continuity and exact localized projectNear.
    const auto gpPreset = loadDrivePreset(configsDir / "r8-gp.json");
    Track gpTrack(gpPreset.track);
    double maxHeightError = 0.0;
    double maxVerticalAccelEstimate = 0.0;
    double previousHeight = 0.0, previousHeight2 = 0.0;
    bool gpFinite = true, gpNormalValid = true;
    const int samples = 2290;
    const double ds = gpTrack.length() / samples;
    for (int i = 0; i < samples; ++i) {
        const auto sample = gpTrack.sample(i * ds);
        const auto surface = gpTrack.surface(sample.x, sample.y);
        gpFinite = gpFinite && std::isfinite(surface.height) && std::isfinite(surface.normalX)
            && std::isfinite(surface.normalY) && std::isfinite(surface.normalZ);
        const double normalLength = std::sqrt(surface.normalX * surface.normalX
            + surface.normalY * surface.normalY + surface.normalZ * surface.normalZ);
        gpNormalValid = gpNormalValid && std::abs(normalLength - 1.0) < 1e-9
            && surface.normalZ > 0.9;
        maxHeightError = std::max(maxHeightError, std::abs(surface.height - sample.z));
        if (i >= 2) {
            const double secondDifference = std::abs(surface.height - 2.0 * previousHeight + previousHeight2);
            maxVerticalAccelEstimate = std::max(maxVerticalAccelEstimate, 30.0 * 30.0 * secondDifference / (ds * ds));
        }
        previousHeight2 = previousHeight;
        previousHeight = surface.height;
    }
    metric("GP surface max height vs centerline sample error m", maxHeightError);
    metric("GP surface max centerline 30 m/s vertical curvature accel m/s2", maxVerticalAccelEstimate);
    check(gpFinite && gpNormalValid && maxHeightError < 2e-3 && maxVerticalAccelEstimate < 2.0,
          "GP elevation surface is continuous with valid smooth normals at 30 m/s spacing");

    // Localized projectNear must exactly equal global project along a moving
    // path (including lateral offsets, wrap and segment changes).
    std::size_t hint = 0;
    double maxProjectionError = 0.0;
    double maxS = 0.0, maxLateral = 0.0, maxZ = 0.0, maxDistance = 0.0;
    double nearHeightError = 0.0;
    bool nearFinite = true;
    const int nearSamples = 2000;
    for (int i = 0; i < nearSamples; ++i) {
        const double s = gpTrack.length() * (0.37 + static_cast<double>(i) / nearSamples);
        const auto sample = gpTrack.sample(s);
        const double lateral = 4.0 * std::sin(static_cast<double>(i) * 0.05);
        const double x = sample.x - sample.tangentY * lateral;
        const double y = sample.y + sample.tangentX * lateral;
        std::size_t used = hint;
        const auto nearProjection = gpTrack.projectNear(x, y, hint, used);
        hint = used;
        const auto fullProjection = gpTrack.project(x, y);
        nearFinite = nearFinite && std::isfinite(nearProjection.s);
        maxS = std::max(maxS, std::abs(nearProjection.s - fullProjection.s));
        maxLateral = std::max(maxLateral, std::abs(nearProjection.lateral - fullProjection.lateral));
        maxZ = std::max(maxZ, std::abs(nearProjection.z - fullProjection.z));
        maxDistance = std::max(maxDistance, std::abs(nearProjection.distance - fullProjection.distance));
        nearHeightError = std::max(nearHeightError,
            std::abs(gpTrack.surface(nearProjection, x, y).height - gpTrack.surface(fullProjection, x, y).height));
        if (nearProjection.segment != fullProjection.segment) ++maxProjectionError;
    }
    metric("GP projectNear exact segment mismatch count", maxProjectionError);
    metric("GP projectNear max s error", maxS);
    metric("GP projectNear max lateral error", maxLateral);
    check(nearFinite && maxProjectionError <= 2.0 && maxS < 1e-12 && maxLateral < 1e-12
          && maxZ < 1e-12 && maxDistance < 1e-12 && nearHeightError < 1e-9,
          "localized track projection exactly matches global projection (ties allowed)");

    // Banked/grade force coupling on the Vehicle effective plane: a free car
    // at rest on a slope accelerates downhill, and vertical tire load carries
    // vehicle weight, without fake banked grip.
    VehicleConfig config;
    config.dragArea = 0.0;
    config.downforceArea = 0.0;
    Vehicle flatCar(config);
    VehicleInput flatInput;
    for (int i = 0; i < 100; ++i) flatCar.step(0.001, flatInput, 0.0);
    check(std::abs(flatCar.state().vx) < 1e-6 && std::abs(flatCar.state().vy) < 1e-6
          && std::abs(flatCar.state().z - config.cgHeight) < 1e-6,
          "flat vehicle stays at rest with zero lateral/grade force");

    Vehicle graded(config);
    VehicleInput gradeInput;
    gradeInput.surfaceSlopeX = 0.05; // rises with +x -> normal pushes -x downhill
    double loadSumAverage = 0.0;
    int loadSamples = 0;
    const double nz = 1.0 / std::sqrt(1.0 + 0.05 * 0.05);
    for (int i = 0; i < 2500; ++i) {
        graded.step(0.001, gradeInput, 0.0);
        if (i >= 1500) {
            double verticalLoadSum = 0.0;
            for (int w = 0; w < 4; ++w)
                verticalLoadSum += graded.state().normalLoad[static_cast<std::size_t>(w)] * nz;
            loadSumAverage += verticalLoadSum;
            ++loadSamples;
        }
    }
    loadSumAverage /= loadSamples;
    const double gradeAccel = graded.state().vx / (2500 * 0.001);
    metric("constant grade 0.05 vehicle acceleration m/s2", gradeAccel);
    metric("constant grade vertical load sum / weight", loadSumAverage / (config.mass * 9.81));
    check(gradeAccel < -0.25 && gradeAccel > -0.7
          && std::abs(gradeAccel + 9.81 * 0.05) < 0.15
          && std::abs(loadSumAverage / (config.mass * 9.81) - 1.0) < 0.03,
          "constant grade produces downhill gravity force with vertical load balance");

    // Gentle bank on normal asphalt can be held by tire lateral slip force
    // (real grip), while the same bank on near-zero-grip ice slides downhill
    // under the banked normal-force/gravity coupling. No fake banked grip.
    Vehicle bankedGrip(config);
    Vehicle bankedIce(config);
    VehicleInput bankInput;
    bankInput.surfaceSlopeY = 0.05; // rises with +y (left) -> normal pushes -y downhill
    VehicleInput iceInput = bankInput;
    iceInput.surfaceGrip = 0.01;
    for (int i = 0; i < 2500; ++i) {
        bankedGrip.step(0.001, bankInput, 0.0);
        bankedIce.step(0.001, iceInput, 0.0);
    }
    const Vec3 gripWorldVelocity = bankedGrip.state().orientation.rotate(
        {bankedGrip.state().vx, bankedGrip.state().vy, bankedGrip.state().vz});
    const Vec3 iceWorldVelocity = bankedIce.state().orientation.rotate(
        {bankedIce.state().vx, bankedIce.state().vy, bankedIce.state().vz});
    metric("banked 0.05 asphalt lateral drift velocity m/s", gripWorldVelocity.y);
    metric("banked 0.05 ice lateral slide velocity m/s", iceWorldVelocity.y);
    metric("banked 0.05 ice roll rad", bankedIce.state().roll);
    metric("banked 0.05 asphalt roll rad", bankedGrip.state().roll);
    check(std::abs(gripWorldVelocity.y) < 0.05
          && iceWorldVelocity.y < -0.25
          && std::isfinite(bankedIce.state().roll) && std::isfinite(bankedGrip.state().roll)
          && std::abs(bankedIce.state().roll) > 1e-4,
          "banked surface couples gravity/normal force physically (ice slides, grip holds, body rolls)");
}

void suspensionTests() {
    VehicleConfig config;
    config.validate();
    const double gravity = 9.81;
    const double cornerSprungFront = 0.5 * config.sprungMass() * config.frontShare();
    const double cornerSprungRear = 0.5 * config.sprungMass() * (1.0 - config.frontShare());
    const double kSeriesFront = config.suspensionStiffnessFront * config.tireVerticalStiffness
        / (config.suspensionStiffnessFront + config.tireVerticalStiffness);
    const double kSeriesRear = config.suspensionStiffnessRear * config.tireVerticalStiffness
        / (config.suspensionStiffnessRear + config.tireVerticalStiffness);
    const double rideFront = std::sqrt(kSeriesFront / cornerSprungFront) / (2.0 * pi);
    const double rideRear = std::sqrt(kSeriesRear / cornerSprungRear) / (2.0 * pi);
    const double zetaFront = config.suspensionDampingFront
        / (2.0 * std::sqrt(kSeriesFront * cornerSprungFront));
    const double zetaRear = config.suspensionDampingRear
        / (2.0 * std::sqrt(kSeriesRear * cornerSprungRear));
    const double rollShare = config.rollStiffnessFrontShare();
    const double frontRoll = 0.5 * config.trackWidth * config.trackWidth
        * (config.suspensionStiffnessFront + 2.0 * config.antiRollStiffnessFront);
    const double rearRoll = 0.5 * config.trackWidth * config.trackWidth
        * (config.suspensionStiffnessRear + 2.0 * config.antiRollStiffnessRear);
    metric("suspension effective front ride frequency Hz", rideFront);
    metric("suspension effective rear ride frequency Hz", rideRear);
    metric("suspension front damping ratio", zetaFront);
    metric("suspension rear damping ratio", zetaRear);
    metric("suspension roll stiffness front N m/rad", frontRoll);
    metric("suspension roll stiffness rear N m/rad", rearRoll);
    metric("suspension roll stiffness front share", rollShare);
    metric("suspension roll stiffness total N m/rad", frontRoll + rearRoll);
    check(rideFront > 1.6 && rideFront < 2.0 && rideRear > 1.55 && rideRear < 1.95
          && zetaFront > 0.4 && zetaFront < 0.65 && zetaRear > 0.35 && zetaRear < 0.65
          && frontRoll > 80000.0 && frontRoll < 140000.0
          && rearRoll > 90000.0 && rearRoll < 160000.0
          && std::abs(rollShare - 71000.0 / 162000.0) < 1e-6
          && rollShare > 0.42 && rollShare < 0.46,
          "effective series-compliance ride frequencies, damping and 43.8% front roll share");

    // Legacy roll_stiffness_front field is documented compatibility-only and
    // no longer drives the actual computed roll share.
    VehicleConfig legacy = config;
    legacy.rollStiffnessFront = 0.0;
    check(std::abs(legacy.rollStiffnessFrontShare() - config.rollStiffnessFrontShare()) < 1e-15,
          "deprecated roll stiffness front field does not alter derived roll share");

    // ARB uses clamped travel beyond stops. With stop stiffness zero, initial
    // roll creates raw compression far beyond travel limits but the ARB force
    // must use clamped travel exactly.
    VehicleConfig arb = config;
    arb.bumpStopStiffness = 0.0;
    arb.reboundStopStiffness = 0.0;
    arb.tire.rollingResistance = 0.0;
    VehicleState rolled;
    rolled.roll = 0.30;
    Vehicle arbVehicle(arb, rolled);
    arbVehicle.step(1e-9, {}, 0.0);
    const auto& arbState = arbVehicle.state();
    const auto staticCorner = [&](int wheel) {
        return (wheel < 2 ? 0.5 * arb.sprungMass() * gravity * arb.frontShare()
                          : 0.5 * arb.sprungMass() * gravity * (1.0 - arb.frontShare()));
    };
    std::array<double, 4> travel{};
    for (int w = 0; w < 4; ++w) {
        const auto i = static_cast<std::size_t>(w);
        travel[i] = std::clamp(arbState.suspensionCompression[i],
            -arb.maxSuspensionRebound, arb.maxSuspensionCompression);
    }
    const double frontArb = arb.antiRollStiffnessFront * (travel[frontLeft] - travel[frontRight]);
    const double rearArb = arb.antiRollStiffnessRear * (travel[rearLeft] - travel[rearRight]);
    const std::array<double, 4> expectedArbForce{
        staticCorner(0) + arb.suspensionStiffnessFront * travel[frontLeft] + frontArb,
        staticCorner(1) + arb.suspensionStiffnessFront * travel[frontRight] - frontArb,
        staticCorner(2) + arb.suspensionStiffnessRear * travel[rearLeft] + rearArb,
        staticCorner(3) + arb.suspensionStiffnessRear * travel[rearRight] - rearArb,
    };
    double arbError = 0.0;
    for (int w = 0; w < 4; ++w)
        arbError = std::max(arbError, std::abs(arbState.suspensionForce[static_cast<std::size_t>(w)]
                                              - expectedArbForce[static_cast<std::size_t>(w)]));
    metric("ARB clamped-travel force error N", arbError);
    metric("ARB raw compression beyond stop front-left m", std::abs(arbState.suspensionCompression[frontLeft]) - arb.maxSuspensionRebound);
    check(arbError < 1e-6
          && arbState.suspensionCompression[frontLeft] < -arb.maxSuspensionRebound
          && arbState.suspensionCompression[frontRight] > arb.maxSuspensionCompression,
          "anti-roll bar force uses clamped suspension travel at stops");

    // Damper asymmetry, blow-off and stop damping. Initial vertical velocity
    // yields a known compression rate with zero stop penetration; defaults
    // must reproduce the legacy linear force and asymmetric/blow-off options
    // must match their documented piecewise laws exactly.
    const auto dampingStep = [&](const VehicleConfig& dampingConfig, double vz, double roll) {
        VehicleState state;
        state.vz = vz;
        state.roll = roll;
        Vehicle vehicle(dampingConfig, state);
        vehicle.step(1e-9, {}, 0.0);
        return vehicle.state();
    };
    const auto legacyDamped = dampingStep(arb, -0.1, 0.0);
    // Use config with stops zero and roll such that stops inactive -> use
    // small roll and no vertical acceleration at t=0: choose roll=0? Then
    // vz causes no stop. compressionRate = -vz.
    const auto defaultDamped = dampingStep(config, -0.1, 0.0);
    const double expectedDefaultDampingFront = config.suspensionDampingFront * 0.1;
    const double defaultDampingError = std::abs(
        (defaultDamped.suspensionForce[frontLeft]
         - (0.5 * config.sprungMass() * gravity * config.frontShare()))
        - expectedDefaultDampingFront);
    metric("damper legacy default force error N", defaultDampingError);
    check(defaultDampingError < 1e-6
          && legacyDamped.suspensionForce[frontLeft] == defaultDamped.suspensionForce[frontLeft],
          "default asymmetric fraction 0.5 and blow-off 0 preserve legacy linear damping");

    VehicleConfig asymmetric = config;
    asymmetric.damperCompressionFraction = 0.30;
    asymmetric.damperBlowoffVelocity = 0.05;
    asymmetric.damperBlowoffFactor = 0.5;
    const auto asymOut = dampingStep(asymmetric, -0.1, 0.0);
    // vz=-0.1 -> compressionRate=+0.1 (compression direction); gain=0.6;
    // blow-off keeps 0.05 + (0.10-0.05)*0.5 = 0.075 m/s effective rate.
    const double expectedAsymFront = config.suspensionDampingFront * 0.6 * 0.075;
    const double expectedAsymRear = config.suspensionDampingRear * 0.6 * 0.075;
    const double asymError = std::max({
        std::abs((asymOut.suspensionForce[frontLeft]
                  - 0.5 * config.sprungMass() * gravity * config.frontShare()) - expectedAsymFront),
        std::abs((asymOut.suspensionForce[rearLeft]
                  - 0.5 * config.sprungMass() * gravity * (1.0 - config.frontShare())) - expectedAsymRear),
    });
    metric("damper asym/blow-off force error N", asymError);
    check(asymError < 1e-6, "damper compression asymmetry and digressive blow-off match law");

    // Stop damping: roll 0.30 and vertical motion drive the right corners into
    // the bump stop and left corners into the rebound stop. Isolate damping by
    // zeroing stop stiffness; expected forces use the known compression rate
    // (-vz*cos(roll)).
    VehicleConfig withStopDamping = config;
    withStopDamping.bumpStopStiffness = 0.0;
    withStopDamping.reboundStopStiffness = 0.0;
    VehicleConfig noStopDamping = withStopDamping;
    noStopDamping.bumpStopDamping = 0.0;
    noStopDamping.reboundStopDamping = 0.0;
    const double stopRate = 0.1 * std::cos(0.30);
    const auto stopWith = dampingStep(withStopDamping, -0.1, 0.30);
    const auto stopWithout = dampingStep(noStopDamping, -0.1, 0.30);
    const double expectedBumpIncreaseFront = withStopDamping.bumpStopDamping * stopRate;
    const double bumpDampingError = std::abs(
        (stopWith.suspensionForce[frontRight] - stopWithout.suspensionForce[frontRight])
        - expectedBumpIncreaseFront);
    const auto reboundWith = dampingStep(withStopDamping, 0.1, 0.30);
    const auto reboundWithout = dampingStep(noStopDamping, 0.1, 0.30);
    const double expectedReboundReductionFront = withStopDamping.reboundStopDamping * stopRate;
    const double reboundDampingError = std::abs(
        (reboundWith.suspensionForce[frontLeft] - reboundWithout.suspensionForce[frontLeft])
        + expectedReboundReductionFront);
    metric("bump stop damping force error N", bumpDampingError);
    metric("rebound stop damping force error N", reboundDampingError);
    check(bumpDampingError < 1e-6 && reboundDampingError < 1e-6
          && stopWith.suspensionCompression[frontRight] > withStopDamping.maxSuspensionCompression
          && stopWith.suspensionCompression[frontLeft] < -withStopDamping.maxSuspensionRebound
          && stopWith.suspensionForce[frontRight] > stopWithout.suspensionForce[frontRight] + 100.0
          && reboundWith.suspensionForce[frontLeft] < reboundWithout.suspensionForce[frontLeft] - 100.0,
          "bump/rebound stop damping adds dissipative force beyond travel");

    // Heave/pitch/roll transient decay.
    VehicleState rolledPitch;
    rolledPitch.roll = 0.04;
    rolledPitch.pitch = 0.02;
    Vehicle transient(config, rolledPitch);
    const double initialRoll = std::abs(transient.state().roll);
    const double initialPitch = std::abs(transient.state().pitch);
    double maxLaterRoll = 0.0, maxLaterPitch = 0.0;
    bool transientFinite = true;
    for (int step = 0; step < 4000; ++step) {
        transient.step(0.001, {}, 0.0);
        transientFinite = transientFinite && std::isfinite(transient.state().roll)
            && std::isfinite(transient.state().pitch) && std::isfinite(transient.state().z);
        if (step > 200) {
            maxLaterRoll = std::max(maxLaterRoll, std::abs(transient.state().roll));
            maxLaterPitch = std::max(maxLaterPitch, std::abs(transient.state().pitch));
        }
    }
    const auto& settled = transient.state();
    metric("roll/pitch transient initial roll rad", initialRoll);
    metric("roll/pitch transient residual roll rad", std::abs(settled.roll));
    metric("roll/pitch transient residual pitch rad", std::abs(settled.pitch));
    metric("roll/pitch transient residual z error m", std::abs(settled.z - config.cgHeight));
    check(transientFinite && initialRoll > 0.02 && initialPitch > 0.005
          && std::abs(settled.roll) < 0.002 && std::abs(settled.pitch) < 0.002
          && std::abs(settled.z - config.cgHeight) < 0.003
          && maxLaterRoll < initialRoll && maxLaterPitch < initialPitch
          && settled.speed() < 0.01,
          "roll/pitch/heave transients decay to static equilibrium");

    // Airborne drop / contact loss / wheel hop / bump-stop engagement.
    VehicleConfig dropConfig = config;
    dropConfig.dragArea = 0.0;
    VehicleState airborne;
    airborne.z = config.cgHeight + 0.30;
    Vehicle dropCar(dropConfig, airborne);
    bool sawContactLoss = false, dropFinite = true;
    double minNormal = 1e9, maxCompression = -1e9, maxLoad = 0.0;
    for (int step = 0; step < 6000; ++step) {
        dropCar.step(0.0005, {}, 0.0);
        const auto& s = dropCar.state();
        dropFinite = dropFinite && std::isfinite(s.z) && std::isfinite(s.vz)
            && std::isfinite(s.suspensionCompression[frontLeft])
            && std::isfinite(s.normalLoad[frontLeft]);
        double load = 0.0;
        for (double l : s.normalLoad) load += l;
        minNormal = std::min(minNormal, load);
        maxLoad = std::max(maxLoad, load);
        maxCompression = std::max(maxCompression, s.suspensionCompression[frontLeft]);
        if (load <= 1e-6) sawContactLoss = true;
    }
    metric("airborne drop min total normal load N", minNormal);
    metric("airborne drop max total normal load N", maxLoad);
    metric("airborne drop max suspension compression m", maxCompression);
    metric("airborne drop settled z error m", std::abs(dropCar.state().z - config.cgHeight));
    check(dropFinite && sawContactLoss && maxLoad > 10000.0
          && std::abs(dropCar.state().z - config.cgHeight) < 0.015
          && dropCar.state().speed() < 0.05,
          "wheel drop exhibits contact loss, wheel-hop load peaks and settles");

    VehicleState compressedState;
    compressedState.z = config.cgHeight - 0.15;
    Vehicle bumpCar(config, compressedState);
    bool bumpFinite = true, engagedBump = false;
    double peakBumpCompression = -1e9, peakSuspensionForce = 0.0;
    for (int step = 0; step < 4000; ++step) {
        bumpCar.step(0.0005, {}, 0.0);
        const auto& s = bumpCar.state();
        bumpFinite = bumpFinite && std::isfinite(s.z) && std::isfinite(s.vz)
            && std::isfinite(s.suspensionForce[frontLeft]);
        peakBumpCompression = std::max(peakBumpCompression, s.suspensionCompression[frontLeft]);
        peakSuspensionForce = std::max(peakSuspensionForce, std::abs(s.suspensionForce[frontLeft]));
        if (s.suspensionCompression[frontLeft] > config.maxSuspensionCompression) engagedBump = true;
    }
    metric("bump-stop test peak compression m", peakBumpCompression);
    metric("bump-stop test peak suspension force N", peakSuspensionForce);
    check(bumpFinite && engagedBump && peakBumpCompression > config.maxSuspensionCompression
          && peakBumpCompression < config.maxSuspensionCompression + 0.10
          && peakSuspensionForce > 10000.0
          && std::abs(bumpCar.state().z - config.cgHeight) < 0.02
          && bumpCar.state().speed() < 0.05,
          "bump-stop engagement remains bounded and settles without numerical failure");
}

void handlingTests() {
    VehicleConfig config;
    config.validate();
    constexpr double dt = 0.001;

    // Skidpad steady-state understeer gradient from two constant-radius
    // speed-held tests using direct road-wheel steering.
    auto skidpad = [&](double steerInput, double speed) {
        Vehicle vehicle(config, movingState(config, speed));
        const int steps = 5000;
        double sumYaw = 0.0, sumAy = 0.0, sumSlip = 0.0;
        int count = 0;
        for (int step = 0; step < steps; ++step) {
            const auto& state = vehicle.state();
            const double accel = std::clamp(1.5 * (speed - state.vx), -4.0, 4.0);
            VehicleInput input;
            input.steer = steerInput;
            vehicle.step(dt, input, accel * config.sprungMass() * config.tire.radius);
            if (step > steps - 1000) {
                const auto& s = vehicle.state();
                sumYaw += s.yawRate;
                sumAy += s.ay;
                sumSlip += s.slipAngle[frontLeft];
                ++count;
            }
        }
        const auto& s = vehicle.state();
        const double yawAvg = sumYaw / count;
        const double ayAvg = sumAy / count;
        const double delta = s.steerAngle;
        const double gradient = (delta - config.wheelbase() * yawAvg / speed) / std::max(1e-6, ayAvg);
        return std::array<double, 6>{yawAvg, ayAvg, delta, gradient, sumSlip / count, s.vx};
    };
    const auto skidLow = skidpad(0.08, 15.0);
    const auto skidHigh = skidpad(0.16, 15.0);
    metric("skidpad low steer yaw rate rad/s", skidLow[0]);
    metric("skidpad low steer lateral accel m/s2", skidLow[1]);
    metric("skidpad low steer understeer gradient rad per m/s2", skidLow[3]);
    metric("skidpad high steer lateral accel m/s2", skidHigh[1]);
    metric("skidpad high steer understeer gradient rad per m/s2", skidHigh[3]);
    check(skidLow[0] > 0.05 && skidLow[1] > 0.5 && skidLow[1] < skidHigh[1]
          && skidHigh[1] < 12.0 && skidLow[5] > 14.5 && skidHigh[5] > 14.0
          && std::isfinite(skidLow[3]) && std::isfinite(skidHigh[3])
          && skidLow[3] > -0.02 && skidLow[3] < 0.05,
          "skidpad steady-state yaw/understeer gradient is physical and monotonic");

    // ISO-like step steer at 20 m/s.
    {
        Vehicle vehicle(config, movingState(config, 20.0));
        const int steps = 3500;
        std::vector<double> yawRates;
        yawRates.reserve(steps);
        double steady = 0.0, peakAfterStep = 0.0, maxRoll = 0.0, maxSlip = 0.0;
        bool finite = true;
        for (int step = 0; step < steps; ++step) {
            const double t = step * dt;
            const auto& state = vehicle.state();
            const double accel = std::clamp(1.5 * (20.0 - state.vx), -4.0, 4.0);
            VehicleInput input;
            input.steer = t >= 0.5 ? 0.06 : 0.0;
            vehicle.step(dt, input, accel * config.sprungMass() * config.tire.radius);
            const auto& s = vehicle.state();
            yawRates.push_back(s.yawRate);
            finite = finite && std::isfinite(s.yawRate) && std::isfinite(s.ay) && std::isfinite(s.roll);
            if (t >= 2.8) steady += s.yawRate / 700.0;
            if (t > 0.5) peakAfterStep = std::max(peakAfterStep, s.yawRate);
            maxRoll = std::max(maxRoll, std::abs(s.roll));
            maxSlip = std::max(maxSlip, std::abs(s.slipAngle[frontLeft]));
        }
        int riseIndex = 0;
        while (riseIndex < steps && yawRates[static_cast<std::size_t>(riseIndex)] < 0.1 * steady) ++riseIndex;
        int ninetyIndex = riseIndex;
        while (ninetyIndex < steps && yawRates[static_cast<std::size_t>(ninetyIndex)] < 0.9 * steady) ++ninetyIndex;
        const double riseTime = (ninetyIndex - riseIndex) * dt;
        const double overshoot = steady > 1e-6 ? (peakAfterStep / steady - 1.0) : 0.0;
        metric("step steer steady yaw rate rad/s", steady);
        metric("step steer 10-90% rise time s", riseTime);
        metric("step steer overshoot fraction", overshoot);
        metric("step steer max roll rad", maxRoll);
        check(finite && steady > 0.1 && riseTime > 0.03 && riseTime < 1.5
              && overshoot < 0.5 && maxRoll < 0.12 && maxSlip < 0.35,
              "ISO-like step steer rises smoothly with bounded overshoot/roll");
    }

    // Sinusoidal steering at 20 m/s.
    {
        Vehicle vehicle(config, movingState(config, 20.0));
        double maxAy = 0.0, maxYaw = 0.0, maxRoll = 0.0, maxVy = 0.0;
        bool finite = true;
        for (int step = 0; step < 4000; ++step) {
            const double t = step * dt;
            const auto& state = vehicle.state();
            const double accel = std::clamp(1.5 * (20.0 - state.vx), -4.0, 4.0);
            VehicleInput input;
            input.steer = 0.05 * std::sin(2.0 * pi * 0.5 * t);
            vehicle.step(dt, input, accel * config.sprungMass() * config.tire.radius);
            const auto& s = vehicle.state();
            maxAy = std::max(maxAy, std::abs(s.ay));
            maxYaw = std::max(maxYaw, std::abs(s.yawRate));
            maxRoll = std::max(maxRoll, std::abs(s.roll));
            maxVy = std::max(maxVy, std::abs(s.vy));
            finite = finite && std::isfinite(s.vx) && std::isfinite(s.vy)
                && std::isfinite(s.yawRate) && std::isfinite(s.roll);
        }
        metric("sinusoidal steer max lateral accel m/s2", maxAy);
        metric("sinusoidal steer max yaw rate rad/s", maxYaw);
        metric("sinusoidal steer max lateral velocity m/s", maxVy);
        check(finite && maxAy > 0.3 && maxAy < 12.0 && maxYaw > 0.05 && maxYaw < 2.0
              && maxRoll < 0.12 && maxVy < 2.5,
              "sinusoidal steer response is bounded, symmetric-range and finite");
    }

    // Slalom/lane-change sequence.
    {
        Vehicle vehicle(config, movingState(config, 20.0));
        double maxAy = 0.0, maxRoll = 0.0, lateralPosition = 0.0;
        double minYaw = 1e9, maxYaw = -1e9;
        bool finite = true;
        for (int step = 0; step < 2500; ++step) {
            const double t = step * dt;
            double steer = 0.0;
            if (t < 0.5) steer = 0.06;
            else if (t < 1.0) steer = -0.06;
            else if (t < 1.5) steer = 0.06;
            const auto& state = vehicle.state();
            const double accel = std::clamp(1.5 * (20.0 - state.vx), -4.0, 4.0);
            VehicleInput input;
            input.steer = steer;
            vehicle.step(dt, input, accel * config.sprungMass() * config.tire.radius);
            const auto& s = vehicle.state();
            maxAy = std::max(maxAy, std::abs(s.ay));
            maxRoll = std::max(maxRoll, std::abs(s.roll));
            minYaw = std::min(minYaw, s.yawRate);
            maxYaw = std::max(maxYaw, s.yawRate);
            lateralPosition += s.vy * dt;
            finite = finite && std::isfinite(s.x) && std::isfinite(s.y)
                && std::isfinite(s.yawRate) && std::isfinite(s.roll);
        }
        const auto& s = vehicle.state();
        metric("slalom max lateral accel m/s2", maxAy);
        metric("slalom min/max yaw rate rad/s", minYaw);
        metric("slalom max yaw rate rad/s", maxYaw);
        metric("slalom peak horizontal displacement m", std::abs(lateralPosition));
        check(finite && maxAy < 12.0 && maxRoll < 0.12
              && minYaw < -0.05 && maxYaw > 0.05
              && std::abs(lateralPosition) > 0.05
              && std::isfinite(s.vx) && std::isfinite(s.vy),
              "slalom/lane-change sequence reverses yaw and stays bounded");
    }

    // Braking-in-turn.
    {
        Vehicle vehicle(config, movingState(config, 25.0));
        double maxAy = 0.0, maxRoll = 0.0, minSpeed = 25.0;
        bool finite = true;
        for (int step = 0; step < 1500; ++step) {
            VehicleInput input;
            input.steer = 0.08;
            input.brake = 0.20;
            vehicle.step(dt, input, 0.0);
            const auto& s = vehicle.state();
            maxAy = std::max(maxAy, std::abs(s.ay));
            maxRoll = std::max(maxRoll, std::abs(s.roll));
            minSpeed = std::min(minSpeed, s.vx);
            finite = finite && std::isfinite(s.vx) && std::isfinite(s.vy)
                && std::isfinite(s.yawRate) && std::isfinite(s.slipAngle[frontLeft]);
        }
        const auto& s = vehicle.state();
        metric("braking-in-turn final speed m/s", s.vx);
        metric("braking-in-turn yaw change rad", s.yaw);
        metric("braking-in-turn max lateral accel m/s2", maxAy);
        metric("braking-in-turn max roll rad", maxRoll);
        check(finite && s.vx < 21.0 && s.vx > 5.0 && minSpeed > -0.5
              && s.yaw > 0.03 && maxAy > 0.5 && maxAy < 12.0 && maxRoll < 0.15,
              "braking-in-turn decelerates with physical yaw/lateral response");
    }

    // Lift-off in a gentle turn.
    {
        Vehicle vehicle(config, movingState(config, 25.0));
        double speedAtLiftOff = 25.950;
        double yawAtLiftOff = 0.0;
        for (int step = 1; step <= 2000; ++step) {
            const double t = step * dt;
            const auto& state = vehicle.state();
            const bool holding = t < 0.5;
            const double accel = holding ? std::clamp(1.5 * (25.0 - state.vx), -4.0, 4.0) : 0.0;
            VehicleInput input;
            input.steer = 0.04;
            vehicle.step(dt, input, accel * config.sprungMass() * config.tire.radius);
            if (step == 500) {
                speedAtLiftOff = vehicle.state().vx;
                yawAtLiftOff = vehicle.state().yaw;
            }
        }
        const auto& s = vehicle.state();
        metric("lift-off speed before m/s", speedAtLiftOff);
        metric("lift-off speed after m/s", s.vx);
        metric("lift-off yaw change rad", s.yaw - yawAtLiftOff);
        check(std::isfinite(s.vx) && std::isfinite(s.vy) && std::isfinite(s.yawRate)
              && s.vx < speedAtLiftOff - 0.15 && s.vx > 15.0
              && std::abs(s.roll) < 0.15,
              "lift-off coasting decelerates without loss of stability");
    }

    // Coast-down and analytical aero sanity.
    {
        const auto coast = [&](double dragArea) {
            VehicleConfig c = config;
            c.dragArea = dragArea;
            c.tire.rollingResistance = 0.0;
            Vehicle vehicle(c, movingState(c, 30.0));
            const double initialSpeed = 30.0;
            for (int step = 0; step < 2000; ++step) vehicle.step(dt, {}, 0.0);
            return std::array<double, 2>{initialSpeed - vehicle.state().vx, vehicle.state().vx};
        };
        const auto dragged = coast(config.dragArea);
        const auto clean = coast(0.0);
        const double aeroForce = 0.5 * config.airDensity * config.dragArea * 30.0 * 30.0;
        const double expectedAeroDecel = aeroForce / config.sprungMass();
        const double measuredExtraDecel = (dragged[0] - clean[0]) / 2.0;
        metric("coast-down drag speed loss 2 s m/s", dragged[0]);
        metric("coast-down dragless speed loss 2 s m/s", clean[0]);
        metric("coast-down analytical initial aero decel m/s2", expectedAeroDecel);
        metric("coast-down measured extra aero decel m/s2", measuredExtraDecel);
        check(dragged[0] > clean[0] + 0.25 && std::abs(clean[0]) < 1e-4 && dragged[1] > 20.0
              && std::abs(measuredExtraDecel - expectedAeroDecel) / expectedAeroDecel < 0.10,
              "coast-down deceleration matches quadratic drag on sprung mass");
    }

    // Raw vs assisted limit behavior on the real 14-DOF vehicle + controller.
    auto rawProfile = [](double) { return 0.35; };
    auto steerRightProfile = [](double) { return -0.35; };
    SteeringOptions assistedOptions;
    SteeringOptions rawOptions;
    rawOptions.raw = true;
    const auto assisted = runControllerVehicle(config, assistedOptions, 18.0, 3.0, rawProfile, true);
    const auto raw = runControllerVehicle(config, rawOptions, 18.0, 3.0, rawProfile, true);
    const auto mirroredAssisted = runControllerVehicle(config, assistedOptions, 18.0, 3.0, steerRightProfile, true);
    const auto mirroredRaw = runControllerVehicle(config, rawOptions, 18.0, 3.0, steerRightProfile, true);
    metric("raw steering max front slip angle rad", raw.maxFrontSlip);
    metric("assisted steering max front slip angle rad", assisted.maxFrontSlip);
    metric("raw steering final front slip angle rad", raw.finalFrontSlip);
    metric("assisted steering final front slip angle rad", assisted.finalFrontSlip);
    metric("raw steering max lateral accel m/s2", raw.maxAbsLateralAccel);
    metric("assisted steering max lateral accel m/s2", assisted.maxAbsLateralAccel);
    metric("raw steering max yaw rate rad/s", raw.maxAbsYawRate);
    metric("assisted steering max yaw rate rad/s", assisted.maxAbsYawRate);
    metric("raw steering max roll rad", raw.maxAbsRoll);
    metric("assisted steering max roll rad", assisted.maxAbsRoll);
    metric("raw/assisted left-right lateral symmetry error",
           std::abs(raw.maxAbsLateralAccel - mirroredRaw.maxAbsLateralAccel)
               + std::abs(assisted.maxAbsLateralAccel - mirroredAssisted.maxAbsLateralAccel));
    check(assisted.finite && raw.finite && mirroredAssisted.finite && mirroredRaw.finite
          && raw.maxFrontSlip > config.tire.peakSlipAngle
          && raw.maxFrontSlip > 1.25 * assisted.maxFrontSlip
          && assisted.maxAbsRoll < 0.15 && raw.maxAbsRoll < 0.35
          && std::abs(raw.maxAbsLateralAccel - mirroredRaw.maxAbsLateralAccel) < 0.05
          && std::abs(assisted.maxAbsLateralAccel - mirroredAssisted.maxAbsLateralAccel) < 1e-6,
          "raw steering reaches past peak slip while default assisted target limits slip");

    // Assisted default matches yaw target under normal grip (closed-loop trim).
    metric("assisted steering final yaw rate rad/s", assisted.finalYawRate);
    metric("assisted steering final yaw target rad/s", assisted.finalYawTarget);
    metric("assisted steering final trim rad", assisted.finalSteeringTrim);
    check(assisted.finite && std::abs(assisted.finalSteeringTrim) <= SteeringOptions{}.yawTrimLimit + 1e-12
          && raw.finalSteeringTrim == 0.0 && raw.finalYawTarget == 0.0
          && assisted.finalLateralLimit > 1.0
          && assisted.finalLateralLimit <= SteeringOptions{}.assistLimit + 1e-9,
          "assisted yaw trim stays bounded and raw reports no yaw target/trim");

    // Off-track / low-grip yaw and recovery integration on the real vehicle:
    // full steer on 0.35-grip grass still yaws under surface-limited target,
    // retains nominal feedforward authority, and relaxes on grip recovery.
    {
        Vehicle grassCar(config, movingState(config, 15.0));
        SteeringController grassController;
        double maxGrassLimit = 0.0, maxGrassYawRate = 0.0, finalYawRate = 0.0;
        double grassYawAtRelease = 0.0, maxGrassTrim = 0.0;
        bool finite = true;
        for (int step = 0; step < 2400; ++step) {
            const double t = step * dt;
            const double grip = t < 1.6 ? 0.35 : 1.0;
            const double steer = t < 0.8 ? 1.0 : 0.0;
            const auto& state = grassCar.state();
            const double capacity = lateralGripCapacity(config, state, 1.0);
            SteeringControllerInput input;
            input.dt = dt;
            input.steerInput = steer;
            input.speed = state.speed();
            input.vx = state.vx;
            input.longitudinalAccel = state.ax;
            input.yawRate = state.yawRate;
            input.frontSlipAngle = std::max(std::abs(state.slipAngle[frontLeft]),
                                            std::abs(state.slipAngle[frontRight]));
            input.nominalCapacity = capacity;
            input.surfaceCapacity = capacity * grip;
            input.maxSteerAngle = config.maxSteerAngle;
            input.wheelbase = config.wheelbase();
            input.peakSlipAngle = config.tire.peakSlipAngle;
            const auto& output = grassController.update(input);
            VehicleInput vehicleInput;
            vehicleInput.steer = output.steerCommand;
            vehicleInput.surfaceGrip = grip;
            const double accel = std::clamp(1.5 * (15.0 - state.vx), -4.0, 4.0);
            grassCar.step(dt, vehicleInput, accel * config.sprungMass() * config.tire.radius);
            if (t < 1.6) {
                maxGrassLimit = std::max(maxGrassLimit, output.lateralLimit);
                maxGrassTrim = std::max(maxGrassTrim, std::abs(output.steeringTrim));
            }
            maxGrassYawRate = std::max(maxGrassYawRate, std::abs(grassCar.state().yawRate));
            if (step == 800) grassYawAtRelease = grassCar.state().yaw;
            finalYawRate = std::abs(grassCar.state().yawRate);
            finite = finite && std::isfinite(grassCar.state().yaw)
                && std::isfinite(grassCar.state().yawRate)
                && std::isfinite(output.steerCommand);
        }
        metric("off-track grass yaw at maneuver rad", grassYawAtRelease);
        metric("off-track grass max yaw rate rad/s", maxGrassYawRate);
        metric("off-track grass max lateral limit m/s2", maxGrassLimit);
        metric("off-track release final yaw rate rad/s", finalYawRate);
        check(finite && grassYawAtRelease > 0.02 && maxGrassYawRate > 0.05
              && maxGrassLimit < lateralGripCapacity(config, grassCar.state(), 1.0)
                                     * SteeringOptions{}.gripMargin
              && maxGrassTrim <= SteeringOptions{}.yawTrimLimit + 1e-12
              && finalYawRate < maxGrassYawRate * 0.5,
              "off-track grass yaw is surface-limited with bounded trim and recovers");
    }
}

void presetAndConfigTests(const std::filesystem::path& configsDir) {
    const auto defaults = defaultDrivePreset();
    defaults.validate();
    const auto roundTrip = parseDrivePreset(drivePresetJson(defaults));
    check(roundTrip.steering.raw == defaults.steering.raw
          && roundTrip.steering.smoothing == defaults.steering.smoothing
          && roundTrip.steering.gripMargin == defaults.steering.gripMargin
          && roundTrip.steering.yawRateAssist == defaults.steering.yawRateAssist
          && roundTrip.vehicle.rollStiffnessFront == defaults.vehicle.rollStiffnessFront
          && roundTrip.driveline.maxBrakeTorque == defaults.driveline.maxBrakeTorque,
          "drive preset JSON round-trips steering and legacy fields");
    auto throwsInvalid = [](std::string_view document) {
        try { (void)parseDrivePreset(document); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    };
    const auto custom = parseDrivePreset(R"({
        "steering": {
            "mode": "raw",
            "smoothing_s": 0.02,
            "assist_limit_m_s2": 9.5,
            "grip_margin": 0.85,
            "understeer_gradient": 0.0015,
            "yaw_rate_assist": false,
            "yaw_rate_gain": 0.10,
            "yaw_integral_gain": 0.20,
            "yaw_trim_limit_rad": 0.12
        },
        "suspension": {
            "damper_compression_fraction": 0.35,
            "damper_blowoff_velocity_m_s": 0.12,
            "damper_blowoff_factor": 0.6,
            "bump_stop_damping_n_s_m": 3500.0,
            "rebound_stop_damping_n_s_m": 3600.0
        },
        "vehicle": {"roll_stiffness_front": 0.25},
        "driveline": {"max_brake_torque_nm": 1.0}
    })");
    check(custom.steering.raw && custom.steering.smoothing == 0.02
          && custom.steering.assistLimit == 9.5 && custom.steering.gripMargin == 0.85
          && custom.steering.understeerGradient == 0.0015
          && !custom.steering.yawRateAssist && custom.steering.yawRateGain == 0.10
          && custom.steering.yawIntegralGain == 0.20 && custom.steering.yawTrimLimit == 0.12
          && custom.vehicle.rollStiffnessFront == 0.25
          && custom.driveline.maxBrakeTorque == 1.0
          && custom.vehicle.damperCompressionFraction == 0.35
          && custom.vehicle.damperBlowoffVelocity == 0.12
          && custom.vehicle.damperBlowoffFactor == 0.6
          && custom.vehicle.bumpStopDamping == 3500.0
          && custom.vehicle.reboundStopDamping == 3600.0,
          "drive preset JSON parses steering, damper and legacy compatibility fields");
    const auto suspensionRoundTrip = parseDrivePreset(drivePresetJson(custom));
    check(suspensionRoundTrip.vehicle.damperCompressionFraction == 0.35
          && suspensionRoundTrip.vehicle.damperBlowoffVelocity == 0.12
          && suspensionRoundTrip.vehicle.damperBlowoffFactor == 0.6
          && suspensionRoundTrip.vehicle.bumpStopDamping == 3500.0
          && suspensionRoundTrip.vehicle.reboundStopDamping == 3600.0
          && suspensionRoundTrip.steering.raw
          && suspensionRoundTrip.steering.gripMargin == 0.85,
          "drive preset JSON round-trips new damper and steering fields");
    check(throwsInvalid(R"({"suspension": {"damper_compression_fraction": 1.2}})"),
          "preset rejects invalid damper compression fraction");
    check(throwsInvalid(R"({"suspension": {"damper_blowoff_velocity_m_s": -0.1}})"),
          "preset rejects negative damper blow-off velocity");
    check(throwsInvalid(R"({"suspension": {"damper_blowoff_factor": 0}})"),
          "preset rejects zero damper blow-off factor");
    check(throwsInvalid(R"({"suspension": {"bump_stop_damping_n_s_m": -1}})"),
          "preset rejects negative bump-stop damping");
    check(throwsInvalid(R"({"steering": {"mode": "sport"}})"),
          "preset rejects invalid steering mode");
    check(throwsInvalid(R"({"steering": {"grip_margin": 1.1}})"),
          "preset rejects steering grip margin above one");
    check(throwsInvalid(R"({"steering": {"grip_margin": 0}})"),
          "preset rejects zero steering grip margin");
    check(throwsInvalid(R"({"steering": {"smoothing_s": 0}})"),
          "preset rejects zero steering smoothing");
    check(throwsInvalid(R"({"steering": {"understeer_gradient": 0.05}})"),
          "preset rejects out-of-range understeer gradient");
    check(throwsInvalid(R"({"steering": {"yaw_rate_assist": "yes"}})"),
          "preset rejects non-boolean yaw-rate-assist flag");
    check(throwsInvalid(R"({"steering": {"yaw_trim_limit_rad": 0.6}})"),
          "preset rejects large yaw trim limit");
    check(throwsInvalid(R"({"steering": {"unknown": 1}})"),
          "preset rejects unknown steering key");
    check(throwsInvalid(R"({"tire": {"shape_c": 2.5}})"),
          "preset rejects tire shape C that could invert force");
    const auto oval = loadDrivePreset(configsDir / "r8-oval.json");
    check(oval.vehicle.mass == defaults.vehicle.mass
          && oval.track.centerline.size() == defaults.track.centerline.size()
          && oval.vehicle.damperCompressionFraction == 0.5
          && oval.vehicle.damperBlowoffVelocity == 0.0
          && !oval.steering.raw,
          "r8-oval preset loads with legacy default damper/steering compatibility");
}

void gamepadTests() {
    static_assert(xinputButton::a == 0x1000 && xinputButton::b == 0x2000
                  && xinputButton::x == 0x4000 && xinputButton::y == 0x8000
                  && xinputButton::dpadUp == 0x0001 && xinputButton::dpadDown == 0x0002
                  && xinputButton::dpadLeft == 0x0004 && xinputButton::dpadRight == 0x0008
                  && xinputButton::leftShoulder == 0x0100,
                  "standard XInput button masks");
    GamepadRawState raw;
    raw.buttons = xinputButton::a;
    auto mapped = mapGamepadState(raw);
    check(mapped.handbrake && !mapped.shiftUp && !mapped.shiftDown && !mapped.reset && !mapped.reverse
          && !mapped.clutch, "XInput A maps to handbrake only");
    raw.buttons = xinputButton::x;
    mapped = mapGamepadState(raw);
    check(mapped.shiftUp && !mapped.shiftDown && !mapped.reset && !mapped.handbrake,
          "XInput X maps to shift up only");
    raw.buttons = xinputButton::b;
    mapped = mapGamepadState(raw);
    check(mapped.shiftDown && !mapped.shiftUp && !mapped.reset && !mapped.handbrake,
          "XInput B maps to shift down only");
    raw.buttons = xinputButton::y;
    mapped = mapGamepadState(raw);
    check(mapped.reset && !mapped.shiftUp && !mapped.shiftDown && !mapped.handbrake,
          "XInput Y maps to reset only");
    raw.buttons = xinputButton::dpadDown;
    mapped = mapGamepadState(raw);
    check(mapped.reverse && !mapped.shiftUp && !mapped.shiftDown && !mapped.reset,
          "XInput D-pad down maps to reverse only");
    raw.buttons = xinputButton::leftShoulder;
    mapped = mapGamepadState(raw);
    check(mapped.clutch && !mapped.handbrake, "XInput LB maps to clutch only");
    raw.buttons = xinputButton::dpadUp | xinputButton::dpadLeft | xinputButton::dpadRight;
    mapped = mapGamepadState(raw);
    check(!mapped.handbrake && !mapped.shiftUp && !mapped.shiftDown && !mapped.reset && !mapped.reverse,
          "unused D-pad/button bits do not fire mapped actions");

    bool invalidDeadzone = false;
    try { validateGamepadDeadzoneConfig({1.0, 0.0}); }
    catch (const std::invalid_argument&) { invalidDeadzone = true; }
    try { validateGamepadDeadzoneConfig({0.12, -0.1}); }
    catch (const std::invalid_argument&) { invalidDeadzone = true; }
    check(invalidDeadzone, "gamepad deadzone configuration validation");

    // Radial deadzone continuity, linear rescaling and direct full authority.
    const double dz = GamepadDeadzoneConfig{}.leftStickRadial;
    auto stickMap = [&](double nx, double ny) {
        GamepadRawState state;
        state.thumbLeftX = static_cast<std::int16_t>(std::llround(nx * 32767.0));
        state.thumbLeftY = static_cast<std::int16_t>(std::llround(ny * 32767.0));
        return mapGamepadState(state);
    };
    const auto neutral = stickMap(0.0, 0.0);
    const auto inside = stickMap(0.11, 0.0);
    const auto edgeLow = stickMap(dz - 1e-4, 0.0);
    const auto edgeHigh = stickMap(dz + 1e-4, 0.0);
    const auto half = stickMap(0.5, 0.0);
    const auto full = stickMap(1.0, 0.0);
    const auto fullNeg = stickMap(-1.0, 0.0);
    const auto diagonal = stickMap(0.4, 0.4);
    const double halfNormalized = static_cast<double>(std::llround(0.5 * 32767.0)) / 32767.0;
    const double diagNormalized = static_cast<double>(std::llround(0.4 * 32767.0)) / 32767.0;
    const double diagonalAngleIn = std::atan2(diagNormalized, diagNormalized);
    const double diagonalAngleOut = std::atan2(diagonal.throttle, -diagonal.steer);
    metric("gamepad deadzone edge jump", std::abs(edgeHigh.steer - edgeLow.steer));
    metric("gamepad 0.5 stick mapped steer", half.steer);
    check(neutral.steer == 0.0 && std::abs(inside.steer) < 1e-12
          && std::abs(edgeLow.steer) < 1e-4 && std::abs(edgeHigh.steer) < 1e-3
          && std::abs(edgeHigh.steer - edgeLow.steer) < 5e-4
          && std::abs(half.steer + (halfNormalized - dz) / (1.0 - dz)) < 1e-6
          && std::abs(full.steer + 1.0) < 1e-6 && std::abs(fullNeg.steer - 1.0) < 1e-6
          && full.steer < 0.0 && fullNeg.steer > 0.0,
          "gamepad radial deadzone is continuous, rescaled and preserves full authority");
    check(diagonal.steer < 0.0 && diagonal.throttle > 0.0
          && std::abs(diagonalAngleOut - diagonalAngleIn) < 1e-3
          && std::abs(std::hypot(diagonal.steer, diagonal.throttle)
                      - (std::hypot(diagNormalized, diagNormalized) - dz) / (1.0 - dz)) < 1e-3,
          "gamepad radial deadzone preserves diagonal direction and magnitude");
    GamepadRawState triggers;
    triggers.rightTrigger = 255;
    triggers.leftTrigger = 128;
    mapped = mapGamepadState(triggers);
    check(std::abs(mapped.throttle - 1.0) < 1e-9 && mapped.brake > 0.49 && mapped.brake < 0.51
          && mapped.steer == 0.0,
          "gamepad analog triggers map directly to throttle and brake");
    const auto withTriggerDeadzone = mapGamepadState(triggers, {0.12, 0.1});
    check(std::abs(withTriggerDeadzone.throttle - 1.0) < 1e-9
          && std::abs(withTriggerDeadzone.brake - (128.0 / 255.0 - 0.1) / 0.9) < 1e-9,
          "optional trigger deadzone rescales continuous trigger values");

    GamepadEdgeTracker edges;
    edges.reset();
    GamepadMapping off;
    check(!edges.update(off).any(), "gamepad edge tracker emits nothing when released");
    GamepadMapping up;
    up.shiftUp = true;
    const auto pressUp = edges.update(up);
    const auto holdUp = edges.update(up);
    check(pressUp.shiftUp && !holdUp.shiftUp && !pressUp.shiftDown,
          "gamepad shift-up emits one rising edge");
    GamepadMapping down;
    down.shiftDown = true;
    const auto pressDown = edges.update(down);
    check(pressDown.shiftDown && !pressDown.shiftUp, "gamepad shift-down emits rising edge");
    GamepadMapping both;
    both.shiftUp = both.shiftDown = both.reset = both.reverse = true;
    GamepadEdgeTracker comboEdges;
    comboEdges.reset();
    const auto combo = comboEdges.update(both);
    check(combo.shiftUp && combo.shiftDown && combo.reset && combo.reverse,
          "gamepad simultaneous discrete buttons emit all rising edges");
    edges.reset();
    const auto afterReset = edges.update(both);
    const auto afterResetHold = edges.update(both);
    check(afterReset.shiftUp && afterReset.shiftDown && afterReset.reset && afterReset.reverse
          && !afterResetHold.any(),
          "focus-loss edge reset clears previous state and re-arms on fresh press");
    edges.reset();
    edges.synchronize(both);
    const auto resyncHold = edges.update(both);
    const auto resyncRelease = edges.update(off);
    const auto resyncPress = edges.update(up);
    check(!resyncHold.any() && !resyncRelease.any() && resyncPress.shiftUp,
          "focus-regain synchronize suppresses held-button edges until next press");
}

void keyboardFrameRateTests() {
    // Single long update is integrated in physical time without the old
    // 50 ms render clamp: a 0.10 s frame advances 0.10 s worth of steering.
    KeyboardInputFilter longStep;
    const auto longState = longStep.update({true, false, true, false}, 0.10);
    metric("keyboard 100 ms frame steering", longState.steer);
    metric("keyboard 100 ms frame throttle", longState.throttle);
    check(std::abs(longState.steer - 0.10 / KeyboardInputConfig{}.steeringBuildTime) < 1e-12
          && std::abs(longState.throttle - 0.10 / KeyboardInputConfig{}.throttleRiseTime) < 1e-12
          && longState.steer > 0.6,
          "keyboard filter integrates a 100 ms hitch in physical time without clamp slowdown");

    // Frame-rate matrix 30/60/144 Hz plus a 100 ms hitch. For the same raw
    // key-state sequence over physical frames, splitting integration into
    // fine worker chunks must reproduce the coarse per-frame result exactly.
    struct Frame { KeyboardInputRaw raw; double dt; };
    const std::array<double, 4> frameRates{30.0, 60.0, 144.0, 60.0};
    const KeyboardInputRaw left{true, false, false, false};
    const KeyboardInputRaw right{false, true, true, true};
    const KeyboardInputRaw gas{false, false, true, false};
    const KeyboardInputRaw stop{false, false, false, true};
    const KeyboardInputRaw neutral{};
    bool matrixOk = true;
    double maxMatrixDifference = 0.0;
    for (std::size_t index = 0; index < frameRates.size(); ++index) {
        const double rate = frameRates[index];
        std::vector<Frame> frames;
        double t = 0.0;
        int frame = 0;
        while (t < 1.2) {
            double dt = 1.0 / rate;
            if (index == 3 && frame == 18) dt = 0.10; // explicit 100 ms hitch
            if (t < 0.25) frames.push_back({left, dt});
            else if (t < 0.40) frames.push_back({gas, dt});
            else if (t < 0.60) frames.push_back({right, dt});
            else if (t < 0.75) frames.push_back({left, dt});
            else if (t < 0.85) frames.push_back({stop, dt});
            else frames.push_back({neutral, dt});
            t += dt;
            ++frame;
        }
        KeyboardInputFilter simulation;
        for (const auto& f : frames) simulation.update(f.raw, f.dt);
        const auto simState = simulation.state();

        // Fine chunk version of the exact same per-frame raw sequence.
        KeyboardInputFilter fine;
        for (const auto& f : frames) {
            int chunks = std::max(1, static_cast<int>(std::ceil(f.dt / (1.0 / 1000.0))));
            const double chunkDt = f.dt / chunks;
            for (int c = 0; c < chunks; ++c) fine.update(f.raw, chunkDt);
        }
        const auto fineState = fine.state();
        maxMatrixDifference = std::max({maxMatrixDifference,
            std::abs(simState.steer - fineState.steer),
            std::abs(simState.throttle - fineState.throttle),
            std::abs(simState.brake - fineState.brake)});
        matrixOk = matrixOk && std::isfinite(simState.steer) && std::isfinite(simState.throttle)
            && std::isfinite(simState.brake) && std::abs(simState.steer) <= 1.0;
    }
    metric("keyboard frame-rate/hitch matrix max state difference", maxMatrixDifference);
    check(matrixOk && maxMatrixDifference < 1e-12,
          "keyboard shaping is frame-rate/hitch independent across 30/60/144 Hz + 100 ms hitch");

    // Focus loss reset clears shaped state and resumes from neutral cleanly.
    KeyboardInputFilter focus;
    for (int i = 0; i < 100; ++i) focus.update(left, 0.01);
    const double beforeFocusLoss = focus.state().steer;
    focus.reset();
    const auto afterFocusLoss = focus.update(neutral, 0.02);
    const auto afterFocusLoss2 = focus.update(neutral, 0.02);
    metric("keyboard focus-loss steering before reset", beforeFocusLoss);
    metric("keyboard focus-loss steering after reset", afterFocusLoss.steer);
    check(beforeFocusLoss > 0.9 && afterFocusLoss.steer == 0.0 && afterFocusLoss2.steer == 0.0
          && afterFocusLoss.throttle == 0.0 && afterFocusLoss.brake == 0.0,
          "keyboard focus-loss reset clears steering/pedal shaping without residual");
}

void driveSessionTests(const EngineConfig& cfg, const std::filesystem::path& configsDir) {
    DriveOptions options;
    options.threads = defaultWorkerCount();
    options.gearbox = GearboxType::automatic;
    {
        // Invalid steering option values are rejected by DriveSession.
        bool rejectedGrip = false, rejectedSmooth = false, rejectedTrim = false;
        try { DriveOptions bad = options; bad.steeringGripMargin = 1.2;
              DriveSession session(cfg, {}, {}, defaultTrackConfig(), bad); }
        catch (const std::invalid_argument&) { rejectedGrip = true; }
        try { DriveOptions bad = options; bad.steeringSmoothing = 0.0;
              DriveSession session(cfg, {}, {}, defaultTrackConfig(), bad); }
        catch (const std::invalid_argument&) { rejectedSmooth = true; }
        try { DriveOptions bad = options; bad.steeringYawTrimLimit = 0.8;
              DriveSession session(cfg, {}, {}, defaultTrackConfig(), bad); }
        catch (const std::invalid_argument&) { rejectedTrim = true; }
        check(rejectedGrip && rejectedSmooth && rejectedTrim,
              "DriveSession rejects invalid steering options");
    }
    DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
    DriverInput steerLeft;
    steerLeft.steer = 0.6;
    session.advance(steerLeft, 0.01);
    const auto telemetry = session.telemetry();
    const auto& vehicleState = session.vehicleState();
    const double capacity = lateralGripCapacity(session.vehicle().config(), vehicleState, 1.0);
    const double expectedLimit = std::min(options.steeringAssistLimit,
        capacity * options.steeringGripMargin);
    metric("DriveSession lateral limit telemetry m/s2", telemetry.lateralLimit);
    metric("DriveSession lateral limit from capacity*margin m/s2", expectedLimit);
    metric("DriveSession front-left wheel steer deg", telemetry.wheelSteerAngle[frontLeft] / degrees);
    metric("DriveSession front-right wheel steer deg", telemetry.wheelSteerAngle[frontRight] / degrees);
    metric("DriveSession bicycle steer angle deg", telemetry.steeringAngle / degrees);
    bool wheelMatch = true;
    for (int i = 0; i < 4; ++i)
        wheelMatch = wheelMatch && telemetry.wheelSteerAngle[static_cast<std::size_t>(i)]
            == vehicleState.wheelSteerAngle[static_cast<std::size_t>(i)];
    check(std::abs(telemetry.lateralLimit - expectedLimit) < 1e-4
          && telemetry.lateralLimit <= capacity * options.steeringGripMargin + 1e-4
          && telemetry.steeringAngle == vehicleState.steerAngle
          && wheelMatch
          && telemetry.wheelSteerAngle[frontLeft] > telemetry.wheelSteerAngle[frontRight]
          && telemetry.wheelSteerAngle[frontRight] > 0.0,
          "DriveSession telemetry exposes bicycle steer and exact per-wheel Ackermann angles/limit");

    // DrivelineConfig::maxBrakeTorque is legacy standalone Driveline API only;
    // DriveSession braking capacity comes from VehicleConfig::maxBrakeTorque.
    DrivelineConfig legacyDriveline;
    legacyDriveline.maxBrakeTorque = 1.0;
    legacyDriveline.validate();
    const auto legacyOutput = Driveline(legacyDriveline).couple(
        100.0, 0.0, 0.37, 10.0, 2.4, 0.0, {1.0, 3, 0.5}, 1e-5);
    check(std::abs(legacyOutput.wheelBrakeTorque - 0.5) < 1e-12,
          "legacy standalone Driveline::couple still honors its brake torque field");
    DriveOptions brakeOptions = options;
    brakeOptions.gearbox = GearboxType::dct;
    DriveSession brakeSession(cfg, legacyDriveline, {}, defaultTrackConfig(), brakeOptions);
    brakeSession.advance(DriverInput{}, 0.8);
    DriverInput launch;
    launch.throttle = 0.8;
    brakeSession.advance(launch, 0.20);
    DriverInput brakeInput;
    brakeInput.brake = 1.0;
    brakeSession.advance(brakeInput, 0.00005);
    const double frontBrakeTorque = std::abs(brakeSession.vehicleState().brakeTorque[frontLeft]);
    metric("DriveSession front brake torque with driveline field=1 N m", frontBrakeTorque);
    check(frontBrakeTorque > 1000.0
          && frontBrakeTorque <= 0.62 * 16000.0 * 0.5 + 1.0,
          "DriveSession braking uses VehicleConfig maxBrakeTorque, not driveline legacy field");
}

bool sameVehicleState(const VehicleState& a, const VehicleState& b) {
    return a.time == b.time && a.x == b.x && a.y == b.y && a.z == b.z
        && a.yaw == b.yaw && a.roll == b.roll && a.pitch == b.pitch
        && a.vx == b.vx && a.vy == b.vy && a.vz == b.vz
        && a.rollRate == b.rollRate && a.pitchRate == b.pitchRate && a.yawRate == b.yawRate
        && a.slipRatio == b.slipRatio && a.slipAngle == b.slipAngle
        && a.wheelOmega == b.wheelOmega && a.normalLoad == b.normalLoad
        && a.wheelSteerAngle == b.wheelSteerAngle;
}

void replayDeterminismTest(const EngineConfig& cfg) {
    Replay replay;
    replay.frames.reserve(100);
    for (int i = 0; i < 100; ++i) {
        ReplayFrame frame;
        frame.time = i * 0.005;
        frame.dt = 0.005;
        frame.input.throttle = i < 70 ? 0.8 : 0.0;
        frame.input.steer = i < 30 ? 0.0 : (i < 80 ? 0.25 : -0.15);
        frame.input.brake = i >= 90 ? 0.4 : 0.0;
        frame.input.clutch = 1.0;
        frame.input.ignition = true;
        replay.frames.push_back(frame);
    }
    replay.validate();
    const auto path = std::filesystem::temp_directory_path() / "kinetra-vehicle-physics-replay.tmp";
    saveReplay(replay, path);
    const Replay loaded = loadReplay(path);
    std::filesystem::remove(path);
    DriveOptions options;
    options.threads = defaultWorkerCount();
    options.gearbox = GearboxType::automatic;
    DriveSession sessionA(cfg, {}, {}, defaultTrackConfig(), options);
    DriveSession sessionB(cfg, {}, {}, defaultTrackConfig(), options);
    for (const auto& frame : replay.frames) sessionA.advance(frame.input, frame.dt);
    for (const auto& frame : loaded.frames) sessionB.advance(frame.input, frame.dt);
    const bool sameState = sameVehicleState(sessionA.vehicleState(), sessionB.vehicleState());
    const auto tA = sessionA.telemetry();
    const auto tB = sessionB.telemetry();
    metric("replay determinism final x m", sessionA.vehicleState().x);
    metric("replay determinism final yaw rad", sessionA.vehicleState().yaw);
    metric("replay determinism final speed m/s", tA.speed);
    check(loaded.frames.size() == replay.frames.size() && sameState
          && tA.time == tB.time && tA.speed == tB.speed && tA.rpm == tB.rpm
          && tA.gear == tB.gear && tA.lateralLimit == tB.lateralLimit
          && tA.wheelSteerAngle == tB.wheelSteerAngle
          && tA.speed > 0.5 && std::abs(tA.lateralAcceleration) > 0.01,
          "loaded replay reproduces identical deterministic vehicle/telemetry state");
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2 || argc > 2)
            throw std::runtime_error("expected path to V8 configuration");
        const std::filesystem::path configFile = argv[1];
        const std::filesystem::path configsDir = configFile.parent_path();
        const EngineConfig cfg = loadConfig(configFile);
        tireModelTests();
        lowSpeedTireReferenceTests();
        steeringMassAndControllerTests();
        trackSurfaceTests(configsDir);
        suspensionTests();
        handlingTests();
        presetAndConfigTests(configsDir);
        gamepadTests();
        keyboardFrameRateTests();
        driveSessionTests(cfg, configsDir);
        replayDeterminismTest(cfg);
        if (checksFailed > 0) {
            std::cerr << "Vehicle physics failed: " << checksFailed << " check(s)\n";
            return 1;
        }
        std::cout << "Validation passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Vehicle physics failed: " << error.what() << '\n';
        return 1;
    }
}
