#pragma once

#include "kinetra/driveline.hpp"
#include "kinetra/engine.hpp"
#include "kinetra/steering.hpp"
#include "kinetra/track.hpp"
#include "kinetra/vehicle.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <string_view>

namespace kinetra {

enum class GearboxType { dct = 0, manual = 1, sequential = 2, automatic = 3 };

struct GearboxPresetInfo {
    GearboxType type;
    std::string_view id;
    std::string_view label;
};

inline constexpr std::array<GearboxPresetInfo, 4> gearboxPresets{{
    {GearboxType::dct, "dct", "DCT"},
    {GearboxType::manual, "manual", "MANUAL"},
    {GearboxType::sequential, "sequential", "SEQUENTIAL"},
    {GearboxType::automatic, "automatic", "AUTOMATIC"},
}};

[[nodiscard]] std::string_view gearboxId(GearboxType type);
[[nodiscard]] std::string_view gearboxLabel(GearboxType type);
[[nodiscard]] bool parseGearbox(std::string_view id, GearboxType& result);

// Existing driver-assistance systems that can be toggled at runtime without
// restarting a DriveSession. Toggles affect only the existing branches in
// DriveSession::advance; no new assistance logic is introduced.
enum class DriveAssist : std::size_t {
    tractionControl = 0,
    antiLockBrakes,
    stabilityAssist,
    steeringYawRateAssist,
    autoHold,
    idleAssist,
};

inline constexpr std::size_t driveAssistCount = 6;

struct DriveAssistInfo {
    DriveAssist assist;
    std::string_view id;          // canonical CLI/JSON-style id
    std::string_view label;       // menu/HUD label
    std::string_view shortLabel;  // compact sidebar token
    std::string_view description;
};

// Ordered for the interactive ASSISTS menu and CLI --assist NAME=on|off.
inline constexpr std::array<DriveAssistInfo, driveAssistCount> driveAssistPresets{{
    {DriveAssist::tractionControl, "tc", "TRACTION CONTROL", "TC",
     "Driven-wheel spin throttle reduction"},
    {DriveAssist::antiLockBrakes, "abs", "ANTI-LOCK BRAKES", "ABS",
     "Brake release when wheel slip indicates lockup"},
    {DriveAssist::stabilityAssist, "esc", "STABILITY ASSIST (ESC)", "ESC",
     "Yaw-error brake torque vectoring (85/15 rear/front)"},
    {DriveAssist::steeringYawRateAssist, "steering-assist", "STEERING YAW ASSIST", "STEER",
     "Yaw-rate target PI trim with countersteer; speed-sensitive steering feedforward remains active"},
    {DriveAssist::autoHold, "auto-hold", "AUTO-HOLD", "HOLD",
     "Hold stationary car when throttle is released"},
    {DriveAssist::idleAssist, "idle-assist", "IDLE ASSIST", "IDLE",
     "Drive-mode idle governor target (standalone idle target remains when off)"},
}};

struct DriveAssistSettings {
    bool tractionControl{true};
    bool antiLockBrakes{true};
    bool stabilityAssist{true};
    bool steeringYawRateAssist{true};
    bool autoHold{true};
    bool idleAssist{true};
    bool operator==(const DriveAssistSettings&) const noexcept = default;
};

[[nodiscard]] bool parseDriveAssist(std::string_view id, DriveAssist& result);
// Parses one NAME=on|off declaration (canonical ids plus common aliases,
// case-insensitive). Returns false for unknown names or any value other than
// on/off.
[[nodiscard]] bool parseDriveAssistToggle(std::string_view text, DriveAssist& assist, bool& enabled);
[[nodiscard]] bool driveAssistEnabled(const DriveAssistSettings& settings, DriveAssist assist) noexcept;
void setDriveAssistEnabled(DriveAssistSettings& settings, DriveAssist assist, bool enabled) noexcept;

struct DriveOptions {
    GearboxType gearbox{GearboxType::automatic};
    double clutchEngageTime{0.22};  // s ramp at full demand
    double clutchReleaseTime{0.05}; // s ramp
    double steeringSmoothing{0.04}; // s time constant
    double steeringAssistLimit{12.0}; // m/s^2 upper lateral acceleration target at speed
    double steeringGripMargin{0.92}; // fraction of current tire lateral capacity usable by steering assist
    double steeringUndersteerGradient{0.0020}; // rad/(m/s^2) steering compensation for tire slip
    bool steeringYawRateAssist{true}; // yaw-rate target PI steering trim with automatic countersteer
    double steeringYawRateGain{0.12}; // rad of front steer per rad/s yaw-rate error
    double steeringYawIntegralGain{0.25}; // rad of front steer per integrated rad/s error
    double steeringYawTrimLimit{0.14}; // rad, maximum yaw-rate steering correction
    bool steeringRaw{false};        // opt-in raw/direct steering; bypasses speed-sensitivity, yaw countersteer and grip limiting
    bool sportShift{true};          // sporty shift schedule; false keeps the comfort schedule
    double sportUpshiftRpm{0.0};    // explicit full-throttle override; 0 = engine shift calibration
    double sportDownshiftRpm{0.0};  // explicit braking-downshift override; 0 = engine shift calibration
    double revMatchBlipGain{0.0015}; // throttle fraction per rpm of downshift matching error
    unsigned threads{};             // 0 keeps engine defaults
    bool cuda{};
    bool tractionControl{true};
    bool antiLockBrakes{true};
    bool stabilityAssist{true};     // yaw-error brake torque vectoring (ESC-style)
    bool autoHold{true};            // hold stationary car when throttle is released
    bool idleAssist{true};          // drive-mode idle governor keeps RPM above rough low-RPM band
    double vehicleStep{0.00005};    // s maximum vehicle integration interval (multirate vs engine sub-steps)
    double seededBestLap{0.0};      // s previous best lap carried from a ghost/timing file; 0 = none
    bool engineProfiling{false};    // detailed per-phase engine timers; adds Clock::now calls per step
};

[[nodiscard]] SteeringOptions steeringOptionsFrom(const DriveOptions& options);
void applySteeringOptions(DriveOptions& options, const SteeringOptions& steering);

struct DriverInput {
    double throttle{};
    double brake{};
    double steer{};      // -1..1, positive left
    double handbrake{};
    double clutch{};     // 0 pressed/disengaged .. 1 released; below 0.5 disengages in manual/sequential modes
    bool shiftUp{};
    bool shiftDown{};
    bool reset{};
    bool ignition{true};
    bool reverse{};      // direct reverse-gear request (only engages near standstill)
};

// Sport/automatic/DCT shift calibration helpers (pure functions; manual and
// sequential modes do not use the automatic schedule):
// - EngineConfig optional fields sportWotUpshiftRpm and
//   sportShiftRiseRpmPerSecond provide model-derived per-engine calibration.
//   Missing calibration falls back to a conservative limiter-capped schedule.
// - Sport upshift schedule: light-throttle anchor = max(2*idle, 0.30*optimum),
//   linearly rising to the full-throttle request between 15% and 100% throttle.
// - Full-throttle request = min(optimum/override, limiter ceiling), where the
//   ceiling reserves 1.25% of the limiter plus the calibrated per-engine shift
//   rise rate times the active gearbox shift time (0.08 s automatic, 0.035 s DCT).
// - Comfort schedule (sportShift=false) keeps the previous 6200 RPM target and
//   its conservative limiter cap.
// - Sport downshift/kickdown thresholds and target ceilings derive from the
//   same engine optimum; kickdown candidates are also bounded below 90% of the
//   current throttle upshift threshold to avoid hunting.
[[nodiscard]] double sportLimiterCeilingRpm(const EngineConfig& engineConfig,
                                            GearboxType gearbox,
                                            const DriveOptions& options);
[[nodiscard]] double sportWotUpshiftRequestRpm(const EngineConfig& engineConfig,
                                               GearboxType gearbox,
                                               const DriveOptions& options);
[[nodiscard]] double automaticUpshiftThresholdRpm(const EngineConfig& engineConfig,
                                                  GearboxType gearbox,
                                                  const DriveOptions& options,
                                                  double throttle);
[[nodiscard]] double sportDownshiftThresholdRpm(const EngineConfig& engineConfig,
                                                const DriveOptions& options);
[[nodiscard]] double sportKickdownThresholdRpm(const EngineConfig& engineConfig,
                                               const DriveOptions& options);
[[nodiscard]] double sportDownshiftTargetUpperRpm(const EngineConfig& engineConfig,
                                                  GearboxType gearbox,
                                                  const DriveOptions& options,
                                                  double throttle);

struct DriveTelemetry {
    double time{}, speed{}, rpm{}, speedKmh{};
    double throttle{}, brake{}, steer{}, clutch{};
    double lateral{}, trackDistance{};
    double lapTime{}, bestLapTime{}, lastLapTime{};
    double z{}, roll{}, pitch{};
    double steeringAngle{};       // rad, bicycle-equivalent front steer angle (VehicleState::steerAngle)
    double lateralAcceleration{}; // m/s^2, body-frame lateral specific force
    double frontSlipAngle{};      // rad, max absolute front relaxed slip angle
    double lateralLimit{};        // m/s^2, current surface-limited steering-assist lateral target
    std::array<double, 4> wheelSteerAngle{}; // rad, actual per-wheel steer angles (Ackermann + bump steer)
    double yawRateTarget{};       // rad/s, yaw-rate steering target (forward, zero when inactive)
    double steeringTrim{};        // rad, yaw-rate steering correction added to feedforward angle
    std::array<double, 4> wheelSlipRatio{};
    std::array<double, 4> normalLoad{};
    std::array<double, 4> suspensionCompression{};
    std::array<double, 4> wheelOmega{};
    std::array<double, 4> wheelLongitudinalForce{};
    std::array<double, 4> wheelLateralForce{};
    std::array<double, 4> wheelDriveTorque{};
    int gear{}, targetGear{}, laps{};
    bool shifting{}, offTrack{}, wrongWay{}, barrierContact{}, engineRunning{}, stalled{};
    bool autoHolding{}, stabilityActive{};
    // Enabled state of the six existing driver-assistance systems. The
    // steering flag covers only the yaw-rate target/trim; speed-sensitive
    // steering feedforward remains active when it is false.
    bool assistTractionControl{true}, assistAntiLockBrakes{true}, assistStability{true};
    bool assistSteeringYawRate{true}, assistAutoHold{true}, assistIdle{true};
};

[[nodiscard]] TrackConfig defaultTrackConfig();

class DriveSession {
public:
    DriveSession(EngineConfig engineConfig,
                 DrivelineConfig drivelineConfig = {},
                 VehicleConfig vehicleConfig = {},
                 TrackConfig trackConfig = defaultTrackConfig(),
                 DriveOptions options = {});

    void reset();
    double advance(const DriverInput& input, double maxSimulationTime,
                   const std::function<void(const EngineState&)>& onEngineState = {});

    [[nodiscard]] const Engine& engine() const { return *engine_; }
    [[nodiscard]] const EngineState& engineState() const { return engine_->state(); }
    [[nodiscard]] const Driveline& driveline() const { return driveline_; }
    [[nodiscard]] const DrivelineOutput& drivelineOutput() const { return drivelineOutput_; }
    [[nodiscard]] const WheelDrivelineOutput& drivelineWheels() const { return drivelineWheels_; }
    [[nodiscard]] const Vehicle& vehicle() const { return vehicle_; }
    [[nodiscard]] const VehicleState& vehicleState() const { return vehicle_.state(); }
    [[nodiscard]] const Track& track() const { return track_; }
    [[nodiscard]] const Track::Projection& projection() const { return projection_; }
    [[nodiscard]] const LapTimer& lapTimer() const { return lapTimer_; }
    [[nodiscard]] const DriveOptions& options() const { return options_; }
    // Runtime assist toggles are atomic and take effect at the next vehicle
    // substep inside advance() without resetting time, position or drivetrain
    // state. Defaults come from DriveOptions at construction.
    void setAssistEnabled(DriveAssist assist, bool enabled) noexcept;
    [[nodiscard]] bool assistEnabled(DriveAssist assist) const noexcept;
    void setAssists(const DriveAssistSettings& settings) noexcept;
    [[nodiscard]] DriveAssistSettings assists() const noexcept;
    [[nodiscard]] DriveTelemetry telemetry() const;
    [[nodiscard]] double time() const { return engine_->state().time; }
    [[nodiscard]] int gear() const { return gear_; }
    [[nodiscard]] int targetGear() const { return targetGear_; }
    [[nodiscard]] bool shifting() const { return shiftTimer_ > 0; }
    [[nodiscard]] double clutchEngagement() const { return clutch_; }
    [[nodiscard]] bool offTrack() const { return !track_.onTrack(projection_.lateral); }
    [[nodiscard]] double steeringLateralLimit() const { return lateralLimit_; }

private:
    struct ShiftThresholds {
        double upshift{}, brakeDownshift{}, kickdown{}, downshiftUpper{};
    };
    void updateTransmission(const DriverInput& input, bool shiftUp, bool shiftDown, double dt,
                            const ShiftThresholds& thresholds);
    void updateTrack();

    std::unique_ptr<Engine> engine_;
    Driveline driveline_;
    Vehicle vehicle_;
    Track track_;
    LapTimer lapTimer_;
    DriveOptions options_;
    SteeringController steeringController_;
    Track::Projection projection_{};
    DrivelineOutput drivelineOutput_{};
    WheelDrivelineOutput drivelineWheels_{};
    double surfaceGrip_{1.0};
    double surfaceHeight_{};
    double surfaceSlopeX_{};
    double surfaceSlopeY_{};
    double surfaceRefX_{};
    double surfaceRefY_{};
    double previousEngineStep_{1e-5};
    double trackTimer_{};
    double steeringState_{};
    double steeringTrim_{};
    double yawRateTarget_{};
    std::size_t surfaceHintSegment_{};
    double throttleDemand_{}, brakeDemand_{}, steerDemand_{};
    double engineThrottleCommand_{};
    double lateralLimit_{9.0};
    double revMatchTargetRpm_{};
    double revMatchBlipTimer_{};
    bool revMatchBlipping_{};
    bool reverseRequested_{};
    double vehicleAccumulator_{};
    std::array<double, 4> accumulatedWheelDriveTorque_{};
    std::array<double, 4> accumulatedReflectedInertia_{};
    double clutch_{};
    double shiftTimer_{};
    double dctManualHold_{};
    double revCutTimer_{};
    double lastLapTime_{};
    double stallTimer_{};
    int gear_{1}, targetGear_{1};
    bool starting_{true};
    bool wrongWay_{};
    bool barrierContact_{};
    bool revMatchCut_{};
    bool autoHolding_{};
    bool stabilityActive_{};
    std::array<std::atomic<bool>, driveAssistCount> assist_{};
};

// Simple pure-pursuit autopilot used by scripted tests and the drive demo.
[[nodiscard]] DriverInput autopilotInput(const DriveSession& session);

} // namespace kinetra
