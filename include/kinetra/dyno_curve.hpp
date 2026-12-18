#pragma once

#include "kinetra/driveline.hpp"
#include "kinetra/engine.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace kinetra {

// Metric horsepower (PS / hk) is used consistently for all horsepower readouts:
// 1 PS = 75 kgf*m/s = 735.49875 W exactly. Mechanical horsepower (745.699872 W)
// is deliberately not mixed into any curve, axis or log field.
inline constexpr double wattsPerMetricHorsepower = 735.49875;
inline constexpr double metricHorsepowerPerKilowatt = 1000.0 / wattsPerMetricHorsepower;

[[nodiscard]] inline constexpr double kilowattsToMetricHorsepower(double kw) noexcept {
    return kw * metricHorsepowerPerKilowatt;
}
[[nodiscard]] inline constexpr double metricHorsepowerToKilowatts(double hk) noexcept {
    return hk / metricHorsepowerPerKilowatt;
}

// One cycle-averaged full-load operating point. SI units internally: torque in
// N*m, power in W, speed in RPM for presentation. powerW is computed from
// P = torqueNm * omega with omega = rpm * 2*pi/60.
struct DynoCurvePoint {
    double rpm{};
    double torqueNm{};
    double powerW{};

    [[nodiscard]] double powerKw() const noexcept { return powerW * 1e-3; }
    [[nodiscard]] double powerHk() const noexcept { return kilowattsToMetricHorsepower(powerKw()); }
};

struct DynoCurve {
    std::string engineId;
    std::string engineLabel;
    std::uint64_t configFingerprint{};
    double idleRpm{};
    double limitRpm{};
    std::vector<DynoCurvePoint> points; // ascending RPM
    double progress{};                  // 0..1 sweep completion
    bool complete{};
    bool cancelled{};

    [[nodiscard]] const DynoCurvePoint* maxTorquePoint() const noexcept;
    [[nodiscard]] const DynoCurvePoint* maxPowerPoint() const noexcept;
};

struct DynoCurveProgress {
    double progress{};
    std::vector<DynoCurvePoint> points; // ascending RPM snapshot so far
    bool complete{};
};

struct DynoCurveOptions {
    unsigned threads{1};         // validated Engine worker count (1..12)
    double rpmBinWidth{100.0};   // RPM averaging bin width
    double minRecordRpm{1000.0}; // ignore cycle averages below this speed
    double stopRpm{0.0};         // 0 = stop at the configured limiter
    std::uintptr_t affinityMask{0}; // optional Windows worker affinity override
};

// Computes a full-load dyno curve from the validated Engine model. It reuses
// the same warm start and full-load speed ramp as kinetic scenario.hpp
// fullLoadSweep (throttle 1, passive brake 300 + 0.36*(rpm - target) N*m,
// target 1500 RPM + 1300 RPM/s from 1.05 s) and extends the ramp until the
// limiter or stopRpm. Complete 720-degree cycles are averaged (so combustion
// pulses do not corrupt the curve) and folded into RPM bins. The progress
// callback runs on the calling thread and receives growing snapshots.
[[nodiscard]] DynoCurve computeDynoCurve(const EngineConfig& config, std::string engineId, std::string engineLabel,
                                          const DynoCurveOptions& options = {},
                                          const std::atomic<bool>* cancel = nullptr,
                                          const std::function<void(const DynoCurveProgress&)>& onProgress = {});

// Model-derived full-throttle sport upshift speed from a full-load dyno curve
// and driveline ratios. For each adjacent forward gear pair it finds the engine
// speed where wheel tractive force in the next gear equals the current gear,
// i.e. P(rpm) == P(rpm * ratioNext / ratioCurrent) (gear efficiency and tire
// radius cancel for equal-ratio loss), and returns the highest such crossing.
// If no crossing exists below the curve end (power rises monotonically to the
// limiter), the configured limiter speed is returned. Returns 0 for an invalid
// curve or driveline.
[[nodiscard]] double optimalWotUpshiftRpm(const DynoCurve& curve, const DrivelineConfig& driveline);

// Stable 64-bit FNV-1a fingerprint of the canonical EngineConfig physics/ECU
// JSON. Cached curves are rejected when the engine configuration changes;
// optional sport-shift calibration metadata is excluded.
[[nodiscard]] std::uint64_t dynoConfigFingerprint(const EngineConfig& config);
[[nodiscard]] std::string dynoConfigFingerprintHex(std::uint64_t fingerprint);

// Human-readable CSV cache of precomputed full-load curves for the desktop
// dyno chart: one row per curve point, keyed by engine id and config
// fingerprint. parseDynoCurveCache validates the fingerprint, ordering,
// finiteness and P = torque * omega consistency, returning false on any defect.
[[nodiscard]] std::string dynoCurveCacheCsv(const std::vector<DynoCurve>& curves);
[[nodiscard]] bool parseDynoCurveCache(std::string_view csv, std::string_view engineId,
                                       const EngineConfig& config, DynoCurve& curve);

// Accumulates complete 720-degree four-stroke cycles from consecutive engine
// state samples. Used for dyno curve binning and for the live driving point.
class CycleAverage {
public:
    struct Result {
        double rpm{};
        double torqueNm{};
        double powerW{};
        double duration{};
    };

    // Adds the interval ending at `state` with accepted step `dt`. Returns true
    // and fills `completed` whenever a 720-degree cycle just finished.
    bool update(const EngineState& state, double dt, Result& completed);
    void reset();

private:
    bool have_{};
    double previousAngle_{};
    double sumTime_{}, sumOmega_{}, sumTorque_{}, sumAngle_{};
};

} // namespace kinetra
