#pragma once

#include <numbers>
#include <vector>

namespace kinetra {

inline constexpr double pi = std::numbers::pi_v<double>;
inline constexpr double degrees = pi / 180.0;
inline constexpr double cycle = 4.0 * pi;

struct ValveTiming {
    double open;
    double close;
    double lift;
    double diameter;
    double nose = 0;
};

struct EngineConfig {
    static constexpr double referenceThrottleDiameter = 0.079;
    double bore = 0.0845, stroke = 0.0928, rod = 0.154, compression = 12.5;
    double bankAngle = 90, cylinderSpacing = 0.092;
    std::vector<int> firingOrder{1, 5, 4, 8, 6, 3, 7, 2};
    std::vector<int> banks{0, 0, 0, 0, 1, 1, 1, 1};
    std::vector<double> crankPhase{-1, -1, -1, -1, -1, -1, -1, -1};
    ValveTiming intake{344, 574, 0.0105, 0.031};
    ValveTiming exhaust{133, 376, 0.0100, 0.027};
    double intakeDischarge = 0.72, exhaustDischarge = 0.73;
    double intakeCamRetard = 0, exhaustCamRetard = 0;
    double camRampStartRpm = 4500, camRampEndRpm = 6200, camMinPedal = 0.55, camResponse = 0.12;
    double inertia = 0.25, flywheel = 0.12, baseFriction = 12, viscousFriction = 0.035;
    double idleRpm = 850, limitRpm = 8250, starterTorque = 210, starterRpm = 410;
    double ignitionAdvance = 20, burnDegrees = 57, efficiency = 0.88, airFuelRatio = 13.4;
    double wallTemperature = 415, heatTransfer = 290;
    double gasModel = 0;
    double dx = 0.020, intakeRunner = 0.31, intakeDiameter = 0.043;
    double exhaustRunner = 0.48, exhaustDiameter = 0.039;
    double plenumVolume = 0.0040, collectorVolume = 0.0011, throttleDiameter = referenceThrottleDiameter;
    double intakeLayout = 0;
    double intakeFlapLoss = 0, intakeFlapOpenRpm = 3300, intakeFlapOpenPedal = 0.42, intakeFlapResponse = 0.09;
    double tailLength = 1.24, tailDiameter = 0.062, airboxLength = 0.44, airboxDiameter = 0.083;
    double mufflerLength = 0.26, mufflerDiameter = 0.108, exhaustFriction = 0.024;
    double catalyticLoss = 0.30, resonatorLength = 0.14, resonatorDiameter = 0.024;
    double airFilterLoss = 0.08, exhaustHeatTransfer = 48;
    double crossover = 0, crossoverLength = 0.30, crossoverDiameter = 0.044;

    // Optional automatic/DCT sport-shift calibration metadata. Zero means
    // "not calibrated": DriveSession falls back to a conservative limiter-capped
    // schedule. The fields are calibration data only and are excluded from the
    // engine physics fingerprint / dyno cache key so they do not perturb
    // engine parity or cached dyno curves.
    // sportWotUpshiftRpm: model-derived optimum full-throttle upshift RPM from
    // the full-load dyno curve and the shared driveline ratios (power/tractive
    // force equality between adjacent gears, or the limiter when power rises
    // monotonically to it).
    // sportShiftRiseRpmPerSecond: worst-case full-throttle RPM rise during a
    // sport upshift transient, used with the active gearbox shift time to keep
    // the shift request safely below the configured limiter.
    double sportWotUpshiftRpm = 0.0;
    double sportShiftRiseRpmPerSecond = 0.0;

    [[nodiscard]] double pistonArea() const;
    [[nodiscard]] double displacement() const;
    [[nodiscard]] int intakeBranches() const { return intakeLayout == 0 ? 1 : 2; }
    [[nodiscard]] int intakePlenums() const { return intakeLayout == 2 ? 2 : 1; }
    void validate() const;
};

struct Slider {
    double crownFromTdc;
    double volume;
    double volumeDerivative;
    double pinAlongBank;
    double journalAlongBank;
    double journalAcrossBank;
};

struct CylinderGeometry {
    double firingAngle;
    double phase;
    double bankAngle;
    double station;
    int bank;
};

[[nodiscard]] double wrap(double angle, double period);
[[nodiscard]] Slider slider(const EngineConfig& cfg, double localAngle);
[[nodiscard]] double valveLift(const ValveTiming& valve, double localAngle);
[[nodiscard]] double valveArea(const ValveTiming& valve, double lift);
[[nodiscard]] std::vector<CylinderGeometry> geometry(const EngineConfig& cfg);

} // namespace kinetra
