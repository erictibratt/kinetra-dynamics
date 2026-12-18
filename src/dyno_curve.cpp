#include "kinetra/dyno_curve.hpp"

#include "kinetra/config.hpp"
#include "kinetra/scenario.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace kinetra {
namespace {

struct Bin {
    double time{};
    double omegaTime{};
    double torqueTime{};
};

} // namespace

const DynoCurvePoint* DynoCurve::maxTorquePoint() const noexcept {
    const DynoCurvePoint* best = nullptr;
    for (const auto& point : points)
        if (!best || point.torqueNm > best->torqueNm) best = &point;
    return best;
}

const DynoCurvePoint* DynoCurve::maxPowerPoint() const noexcept {
    const DynoCurvePoint* best = nullptr;
    for (const auto& point : points)
        if (!best || point.powerW > best->powerW) best = &point;
    return best;
}

std::uint64_t dynoConfigFingerprint(const EngineConfig& config) {
    const std::string canonical = configPhysicsJson(config);
    std::uint64_t hash = 14695981039346656037ull;
    for (const unsigned char byte : canonical) {
        hash ^= static_cast<std::uint64_t>(byte);
        hash *= 1099511628211ull;
    }
    return hash;
}

std::string dynoConfigFingerprintHex(std::uint64_t fingerprint) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::hex << std::nouppercase << std::setw(16) << std::setfill('0') << fingerprint;
    return out.str();
}

namespace {
bool sampleDynoPower(const std::vector<DynoCurvePoint>& points, double rpm, double& powerW) {
    if (points.empty() || !std::isfinite(rpm) || rpm < points.front().rpm - 1e-9
        || rpm > points.back().rpm + 1e-9)
        return false;
    if (rpm <= points.front().rpm) { powerW = points.front().powerW; return true; }
    if (rpm >= points.back().rpm) { powerW = points.back().powerW; return true; }
    const auto upper = std::lower_bound(points.begin(), points.end(), rpm,
        [](const DynoCurvePoint& point, double value) { return point.rpm < value; });
    if (upper == points.begin()) { powerW = upper->powerW; return true; }
    const auto& hi = *upper;
    const auto& lo = *(upper - 1);
    const double span = hi.rpm - lo.rpm;
    if (!(span > 0.0)) { powerW = hi.powerW; return true; }
    const double fraction = std::clamp((rpm - lo.rpm) / span, 0.0, 1.0);
    powerW = lo.powerW + fraction * (hi.powerW - lo.powerW);
    return true;
}
} // namespace

double optimalWotUpshiftRpm(const DynoCurve& curve, const DrivelineConfig& driveline) {
    const auto& points = curve.points;
    if (points.size() < 2) return 0.0;
    const int gears = driveline.gearCount();
    if (gears < 2) return 0.0;
    for (std::size_t i = 1; i < points.size(); ++i)
        if (!(points[i].rpm > points[i - 1].rpm) || !std::isfinite(points[i].powerW)) return 0.0;
    const double scanStart = points.front().rpm;
    const double scanEnd = points.back().rpm;
    constexpr double stepRpm = 0.5;
    double bestCrossing = 0.0;
    for (int gear = 1; gear < gears; ++gear) {
        const double currentRatio = std::abs(driveline.totalRatio(gear));
        const double nextRatio = std::abs(driveline.totalRatio(gear + 1));
        if (!(currentRatio > 0.0) || !(nextRatio > 0.0)) continue;
        const double postRatio = nextRatio / currentRatio;
        if (!(postRatio > 0.0 && postRatio < 1.0)) continue;
        const double start = std::max(scanStart, scanStart / postRatio);
        if (!(scanEnd > start)) continue;
        bool havePrevious = false;
        double previousRpm = 0.0;
        double previousDifference = 0.0;
        for (double rpm = start; ; rpm += stepRpm) {
            const double r = std::min(rpm, scanEnd);
            double currentPower = 0.0, nextPower = 0.0;
            if (sampleDynoPower(points, r, currentPower)
                && sampleDynoPower(points, r * postRatio, nextPower)) {
                const double difference = currentPower - nextPower;
                if (havePrevious && previousDifference >= 0.0 && difference < 0.0) {
                    const double denominator = previousDifference - difference;
                    const double root = denominator > 0.0
                        ? previousRpm + (r - previousRpm) * (previousDifference / denominator) : r;
                    bestCrossing = std::max(bestCrossing, root);
                    break;
                }
                if (havePrevious && previousDifference > 0.0 && difference == 0.0) {
                    bestCrossing = std::max(bestCrossing, r);
                    break;
                }
                havePrevious = true;
                previousRpm = r;
                previousDifference = difference;
            }
            if (r >= scanEnd - 1e-12) break;
        }
    }
    if (bestCrossing > 0.0) {
        if (curve.limitRpm > 0.0) bestCrossing = std::min(bestCrossing, curve.limitRpm);
        return bestCrossing;
    }
    return curve.limitRpm > 0.0 ? curve.limitRpm : scanEnd;
}

namespace {
std::string csvSafeLabel(std::string label) {
    std::replace(label.begin(), label.end(), ',', ' ');
    std::replace(label.begin(), label.end(), '\r', ' ');
    std::replace(label.begin(), label.end(), '\n', ' ');
    return label;
}

std::vector<std::string_view> splitCsvLine(std::string_view line) {
    std::vector<std::string_view> fields;
    std::size_t start = 0;
    while (true) {
        const std::size_t comma = line.find(',', start);
        if (comma == std::string_view::npos) {
            fields.push_back(line.substr(start));
            break;
        }
        fields.push_back(line.substr(start, comma - start));
        start = comma + 1;
    }
    return fields;
}

bool parseDouble(std::string_view field, double& value) {
    std::istringstream stream{std::string(field)};
    stream.imbue(std::locale::classic());
    stream >> value;
    if (!stream || !stream.eof()) return false;
    return std::isfinite(value);
}
} // namespace

std::string dynoCurveCacheCsv(const std::vector<DynoCurve>& curves) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(10);
    out << "engine_id,engine_label,idle_rpm,limit_rpm,config_fingerprint,rpm,torque_nm,power_kw\n";
    for (const auto& curve : curves) {
        if (curve.points.empty() || curve.engineId.empty()) continue;
        const std::string label = csvSafeLabel(curve.engineLabel.empty() ? curve.engineId : curve.engineLabel);
        const std::string fingerprint = dynoConfigFingerprintHex(curve.configFingerprint);
        for (const auto& point : curve.points) {
            out << curve.engineId << ',' << label << ',' << curve.idleRpm << ',' << curve.limitRpm << ','
                << fingerprint << ',' << point.rpm << ',' << point.torqueNm << ',' << point.powerKw() << '\n';
        }
    }
    return out.str();
}

bool parseDynoCurveCache(std::string_view csv, std::string_view engineId,
                         const EngineConfig& config, DynoCurve& curve) {
    const std::string expectedFingerprint = dynoConfigFingerprintHex(dynoConfigFingerprint(config));
    const std::string expectedId(engineId);
    DynoCurve parsed;
    parsed.engineId = expectedId;
    parsed.configFingerprint = dynoConfigFingerprint(config);
    parsed.idleRpm = config.idleRpm;
    parsed.limitRpm = config.limitRpm;
    bool sawHeader = false;
    bool sawRow = false;
    std::string rowLabel;
    std::size_t offset = 0;
    while (offset <= csv.size()) {
        const std::size_t newline = csv.find('\n', offset);
        std::string_view line = newline == std::string_view::npos
            ? csv.substr(offset) : csv.substr(offset, newline - offset);
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
        offset = newline == std::string_view::npos ? csv.size() + 1 : newline + 1;
        if (line.empty()) continue;
        const auto fields = splitCsvLine(line);
        if (!sawHeader) {
            if (fields.size() != 8 || fields[0] != "engine_id" || fields[1] != "engine_label"
                || fields[2] != "idle_rpm" || fields[3] != "limit_rpm" || fields[4] != "config_fingerprint"
                || fields[5] != "rpm" || fields[6] != "torque_nm" || fields[7] != "power_kw") return false;
            sawHeader = true;
            continue;
        }
        if (fields.size() != 8) return false;
        if (fields[0] != engineId) continue;
        if (fields[4] != expectedFingerprint) continue;
        double idle = 0.0, limit = 0.0;
        if (!parseDouble(fields[2], idle) || !parseDouble(fields[3], limit)) return false;
        if (std::abs(idle - config.idleRpm) > 1e-6 || std::abs(limit - config.limitRpm) > 1e-6) return false;
        if (rowLabel.empty()) rowLabel = std::string(fields[1]);
        else if (rowLabel != fields[1]) return false;
        DynoCurvePoint point;
        double storedKw = 0.0;
        if (!parseDouble(fields[5], point.rpm) || !parseDouble(fields[6], point.torqueNm)
            || !parseDouble(fields[7], storedKw)) return false;
        if (!(point.rpm > 0.0) || !(point.rpm <= config.limitRpm + 1.0)
            || !(point.torqueNm > -100000.0) || !(point.torqueNm < 100000.0)) return false;
        if (!parsed.points.empty() && !(point.rpm > parsed.points.back().rpm)) return false;
        const double omega = point.rpm * 2.0 * pi / 60.0;
        point.powerW = point.torqueNm * omega;
        const double computedKw = point.powerW * 1e-3;
        if (std::abs(storedKw - computedKw) > 1e-3 * std::max(1.0, std::abs(computedKw))) return false;
        parsed.points.push_back(point);
        sawRow = true;
    }
    if (!sawHeader || !sawRow) return false;
    parsed.engineLabel = rowLabel.empty() ? expectedId : rowLabel;
    parsed.progress = 1.0;
    parsed.complete = true;
    parsed.cancelled = false;
    curve = std::move(parsed);
    return true;
}

void CycleAverage::reset() {
    have_ = false;
    previousAngle_ = 0.0;
    sumTime_ = sumOmega_ = sumTorque_ = sumAngle_ = 0.0;
}

bool CycleAverage::update(const EngineState& state, double dt, Result& completed) {
    bool produced = false;
    if (!have_) {
        have_ = true;
        previousAngle_ = state.angle;
        return false;
    }
    const bool wrapped = state.angle < previousAngle_ && previousAngle_ - state.angle > pi;
    double deltaAngle = wrapped ? state.angle + cycle - previousAngle_ : state.angle - previousAngle_;
    if (deltaAngle < 0.0) deltaAngle = 0.0;
    sumAngle_ += deltaAngle;
    if (dt > 0.0 && std::isfinite(dt)) {
        sumTime_ += dt;
        sumOmega_ += state.omega * dt;
        sumTorque_ += state.shaftTorque * dt;
    }
    if (wrapped) {
        // A reset or a skipped interval can start mid-cycle; only accept a
        // segment that spans essentially one complete 720-degree cycle.
        const bool fullCycle = sumAngle_ >= 0.9 * cycle;
        if (fullCycle && sumTime_ > 0.0) {
            const double meanOmega = sumOmega_ / sumTime_;
            completed.torqueNm = sumTorque_ / sumTime_;
            completed.rpm = meanOmega * 60.0 / (2.0 * pi);
            completed.powerW = completed.torqueNm * meanOmega;
            completed.duration = sumTime_;
            produced = true;
        }
        sumTime_ = sumOmega_ = sumTorque_ = sumAngle_ = 0.0;
    }
    previousAngle_ = state.angle;
    return produced;
}

DynoCurve computeDynoCurve(const EngineConfig& config, std::string engineId, std::string engineLabel,
                           const DynoCurveOptions& options, const std::atomic<bool>* cancel,
                           const std::function<void(const DynoCurveProgress&)>& onProgress) {
    if (options.threads < 1 || options.threads > 12)
        throw std::invalid_argument("dyno curve worker count must be between 1 and 12");
    if (!(options.rpmBinWidth > 0.0) || !std::isfinite(options.rpmBinWidth))
        throw std::invalid_argument("dyno curve RPM bin width must be positive");
    if (!(options.minRecordRpm >= 0.0) || !std::isfinite(options.minRecordRpm))
        throw std::invalid_argument("dyno curve minimum RPM must be finite and non-negative");

    const double stopRpm = options.stopRpm > 0.0
        ? std::min(options.stopRpm, config.limitRpm)
        : config.limitRpm;
    if (!(stopRpm > config.idleRpm))
        throw std::invalid_argument("dyno curve stop RPM must exceed the engine idle speed");

    DynoCurve curve;
    curve.engineId = std::move(engineId);
    curve.engineLabel = std::move(engineLabel);
    curve.configFingerprint = dynoConfigFingerprint(config);
    curve.idleRpm = config.idleRpm;
    curve.limitRpm = config.limitRpm;

    const std::size_t binCount = static_cast<std::size_t>(std::ceil(stopRpm / options.rpmBinWidth)) + 3;
    std::vector<Bin> bins(binCount);
    auto buildPoints = [&]() {
        std::vector<DynoCurvePoint> points;
        points.reserve(binCount);
        for (const auto& bin : bins) {
            if (!(bin.time > 0.0)) continue;
            const double meanOmega = bin.omegaTime / bin.time;
            DynoCurvePoint point;
            point.rpm = meanOmega * 60.0 / (2.0 * pi);
            point.torqueNm = bin.torqueTime / bin.time;
            point.powerW = point.torqueNm * meanOmega;
            points.push_back(point);
        }
        return points;
    };

    Engine engine(config);
    engine.setThreadCount(options.threads, options.affinityMask);

    constexpr double warmupSeconds = 1.05;
    constexpr double sweepStartRpm = 1500.0;
    constexpr double sweepRateRpmPerSecond = 1300.0; // identical slope to fullLoadSweep
    const double maximumSeconds = warmupSeconds
        + (stopRpm + 2200.0 - sweepStartRpm) / sweepRateRpmPerSecond + 2.0;

    CycleAverage cycleAverage;
    CycleAverage::Result cycleResult{};
    bool warmed = false;
    bool collecting = false;
    bool reachedStop = false;
    double minCycleRpm = std::numeric_limits<double>::infinity();
    double lastReportTime = -1.0;
    double lastReportRpm = options.minRecordRpm;
    double progressValue = 0.0;

    auto report = [&](double progress, bool complete) {
        if (!onProgress) return;
        DynoCurveProgress snapshot;
        snapshot.progress = std::clamp(progress, 0.0, 1.0);
        snapshot.points = buildPoints();
        snapshot.complete = complete;
        onProgress(snapshot);
    };

    while (true) {
        if (cancel && cancel->load(std::memory_order_relaxed)) {
            curve.cancelled = true;
            break;
        }
        auto state = engine.state();
        if (state.time >= maximumSeconds) break;

        Control control = warmStart(state);
        if (state.time >= warmupSeconds) {
            control.throttle = 1.0;
            const double target = sweepStartRpm + sweepRateRpmPerSecond * (state.time - warmupSeconds);
            const double rpm = state.rpm();
            control.brake = std::clamp(300.0 + 0.36 * (rpm - target), 0.0, 620.0)
                          * std::clamp((rpm - 650.0) / 650.0, 0.0, 1.0);
        }
        const double dt = engine.step(control);
        state = engine.state();

        if (!warmed && state.time >= warmupSeconds) {
            warmed = true;
            cycleAverage.reset();
            minCycleRpm = std::numeric_limits<double>::infinity();
        } else if (warmed) {
            const bool produced = cycleAverage.update(state, dt, cycleResult);
            if (produced && state.pedal >= 0.99 && state.throttle >= 0.995) {
                if (!collecting) {
                    const double previousMinimum = minCycleRpm;
                    minCycleRpm = std::min(minCycleRpm, cycleResult.rpm);
                    if (std::isfinite(previousMinimum) && cycleResult.rpm > previousMinimum + 20.0
                        && cycleResult.rpm >= options.minRecordRpm && cycleResult.rpm <= stopRpm) {
                        collecting = true;
                    }
                }
                if (collecting && cycleResult.rpm >= options.minRecordRpm && cycleResult.rpm <= stopRpm) {
                    const auto index = static_cast<std::size_t>(cycleResult.rpm / options.rpmBinWidth);
                    if (index < bins.size() && cycleResult.duration > 0.0) {
                        const double cycleOmega = cycleResult.rpm * 2.0 * pi / 60.0;
                        bins[index].time += cycleResult.duration;
                        bins[index].omegaTime += cycleOmega * cycleResult.duration;
                        bins[index].torqueTime += cycleResult.torqueNm * cycleResult.duration;
                        lastReportRpm = std::max(lastReportRpm, cycleResult.rpm);
                    }
                }
            }
        }

        const bool atLimiter = state.limiter || state.rpm() >= stopRpm;
        if (atLimiter) {
            reachedStop = true;
            break;
        }
        if (warmed && state.time - lastReportTime >= 0.06) {
            lastReportTime = state.time;
            progressValue = std::clamp((lastReportRpm - options.minRecordRpm)
                / std::max(1.0, stopRpm - options.minRecordRpm), 0.0, 1.0);
            report(progressValue, false);
        }
    }

    if (warmed && !curve.cancelled && !reachedStop) curve.cancelled = true;
    curve.points = buildPoints();
    curve.complete = reachedStop && !curve.cancelled;
    curve.progress = curve.complete ? 1.0 : progressValue;
    report(curve.progress, curve.complete);
    return curve;
}

} // namespace kinetra
