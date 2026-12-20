#include "kinetra/config.hpp"
#include "kinetra/audio.hpp"
#include "kinetra/audio_probe.hpp"
#include "kinetra/driveline.hpp"
#include "kinetra/drive_session.hpp"
#include "kinetra/dyno_curve.hpp"
#include "kinetra/gauge.hpp"
#include "kinetra/keyboard_input.hpp"
#include "kinetra/presets.hpp"
#include "kinetra/pipe.hpp"
#include "kinetra/replay.hpp"
#include "kinetra/scenario.hpp"
#include "kinetra/tire.hpp"
#include "kinetra/track.hpp"
#include "kinetra/track_presets.hpp"
#include "kinetra/vehicle.hpp"
#ifdef KINETRA_HAS_CUDA
#include "kinetra/cuda_backend.hpp"
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace {

using namespace kinetra;

void check(bool pass, const char* message) {
    if (!pass) throw std::runtime_error(message);
}

void metric(const char* label, double value) {
    std::cout << label << " = " << std::setprecision(9) << value << '\n';
}

void playbackLatencyProbe() {
    constexpr int sourceRate = 48000, captureRate = 44100;
    const auto source = playbackProbe(sourceRate);
    const auto reference = playbackProbe(captureRate);
    constexpr std::size_t offset = 1837;
    std::vector<float> capture(offset + reference.size() + 1200);
    for (std::size_t i = 0; i < capture.size(); ++i)
        capture[i] = static_cast<float>(0.0007 * std::sin(i * 0.19));
    check(!findPlaybackProbe(capture, reference, 0, capture.size(), 5), "accepted an unrelated tone as a latency probe");
    for (std::size_t i = 0; i < reference.size(); ++i) {
        const double pos = static_cast<double>(i) * sourceRate / captureRate;
        const auto first = static_cast<std::size_t>(pos);
        const auto next = std::min(first + 1, source.size() - 1);
        capture[offset + i] -= 0.23f * static_cast<float>(std::lerp(source[first], source[next], pos - first));
    }
    const auto result = findPlaybackProbe(capture, reference, 0, capture.size(), 5);
    check(result && result->sample == offset && result->correlation > 0.97,
          "failed to recover a delayed and resampled playback probe");
    check(!findPlaybackProbe(capture, reference, 0, 100, 5), "latency search returned a marker outside its window");
}

void dynoHold() {
    constexpr double target = 3000, pedal = 0.8, dt = 0.001;
    DynoHold hold(target, pedal);
    EngineState state;
    check(hold(state).starter, "dyno hold must use the starter at rest");
    state.omega = 850 * (2 * pi / 60);
    Control control;
    for (int step = 1050; step < 9000; ++step) {
        state.time = step * dt;
        control = hold(state);
        const double torque = 250 * control.throttle - 0.02 * state.rpm();
        state.omega += dt * (torque - control.brake) / 0.25;
        check(control.brake >= 0 && control.brake <= DynoHold::maximumBrake && !control.starter,
              "dyno hold applied torque beyond the absorber range");
    }
    const double equilibrium = 250 * pedal - 0.02 * target;
    metric("dyno equilibrium speed error (RPM)", state.rpm() - target);
    check(std::abs(state.rpm() - target) < 1 && std::abs(control.brake - equilibrium) < 0.2,
          "dyno hold failed the passive crank equilibrium");
}

void dynoCurve(const std::filesystem::path& file) {
    // Metric horsepower (PS / hk) = 735.49875 W exactly; mechanical hp is not used.
    const double hkPerKw = kilowattsToMetricHorsepower(1.0);
    check(std::abs(wattsPerMetricHorsepower - 735.49875) < 1e-12
          && std::abs(hkPerKw - 1000.0 / 735.49875) < 1e-12
          && std::abs(kilowattsToMetricHorsepower(100.0) - 135.96216173039045) < 1e-9
          && std::abs(metricHorsepowerToKilowatts(kilowattsToMetricHorsepower(73.5)) - 73.5) < 1e-12,
          "metric horsepower conversion");

    // P = T * omega in SI, converted only for presentation.
    DynoCurvePoint synthetic;
    synthetic.rpm = 4000.0;
    synthetic.torqueNm = 300.0;
    synthetic.powerW = synthetic.torqueNm * synthetic.rpm * 2.0 * pi / 60.0;
    check(std::abs(synthetic.powerKw() - 125.66370614359172) < 1e-9
          && std::abs(synthetic.powerHk() - kilowattsToMetricHorsepower(synthetic.powerKw())) < 1e-12
          && std::abs(synthetic.powerW - synthetic.torqueNm * (synthetic.rpm * 2.0 * pi / 60.0)) < 1e-9,
          "dyno point power torque RPM consistency");
    DynoCurve markerCurve;
    check(markerCurve.maxTorquePoint() == nullptr && markerCurve.maxPowerPoint() == nullptr,
          "empty dyno curve has no maxima");
    for (const auto& source : {std::pair{3000.0, 300.0}, std::pair{4000.0, 330.0}, std::pair{5200.0, 280.0}}) {
        DynoCurvePoint point;
        point.rpm = source.first;
        point.torqueNm = source.second;
        point.powerW = point.torqueNm * point.rpm * 2.0 * pi / 60.0;
        markerCurve.points.push_back(point);
    }
    check(markerCurve.maxTorquePoint() && markerCurve.maxTorquePoint()->rpm == 4000.0
          && markerCurve.maxPowerPoint() && markerCurve.maxPowerPoint()->rpm == 5200.0,
          "dyno curve maximum markers");

    // CycleAverage removes combustion pulses over a full 720-degree cycle and
    // derives power from the same cycle-averaged torque and speed.
    {
        constexpr double rpm = 4000.0;
        const double omega = rpm * 2.0 * pi / 60.0;
        constexpr int samplesPerCycle = 720;
        const double dt = cycle / omega / samplesPerCycle;
        CycleAverage average;
        CycleAverage::Result result;
        EngineState state;
        state.omega = omega;
        state.angle = 0.0;
        int completed = 0;
        double lastTorque = 0.0, lastPower = 0.0, lastDuration = 0.0;
        for (int i = 0; i < samplesPerCycle * 3; ++i) {
            state.angle = wrap(state.angle + omega * dt, cycle);
            state.time += dt;
            state.shaftTorque = 100.0 + 200.0 * std::sin(state.angle) * std::sin(state.angle);
            if (average.update(state, dt, result)) {
                ++completed;
                lastTorque = result.torqueNm;
                lastPower = result.powerW;
                lastDuration = result.duration;
                check(std::abs(result.rpm - rpm) < 0.5
                      && std::abs(result.torqueNm - 200.0) < 1.0
                      && std::abs(result.powerW - result.torqueNm * omega) < 1e-6,
                      "cycle average torque, speed and power consistency");
            }
        }
        check(completed >= 2 && std::abs(lastPower - lastTorque * omega) < 1e-6
              && std::abs(lastDuration - cycle / omega) < 1e-3,
              "cycle average completed cycles");
        // Resetting mid-cycle must not emit a partial-cycle average.
        average.reset();
        const int beforeReset = completed;
        for (int i = 0; i < samplesPerCycle / 2; ++i) {
            state.angle = wrap(state.angle + omega * dt, cycle);
            state.shaftTorque = 300.0;
            if (average.update(state, dt, result)) ++completed;
        }
        average.reset();
        for (int i = 0; i < samplesPerCycle / 2 + 10; ++i) {
            state.angle = wrap(state.angle + omega * dt, cycle);
            state.shaftTorque = 300.0;
            if (average.update(state, dt, result)) ++completed;
        }
        check(completed == beforeReset, "cycle average rejects partial cycles after reset");
    }

    // Cache serialization, fingerprint validation, engine-id filtering and corruption rejection.
    {
        const auto v8 = loadConfig(file);
        const auto inline4 = loadConfig(file.parent_path() / "inline4.json");
        auto makeCurve = [](std::string id, std::string label, const EngineConfig& config) {
            DynoCurve curve;
            curve.engineId = std::move(id);
            curve.engineLabel = std::move(label);
            curve.configFingerprint = dynoConfigFingerprint(config);
            curve.idleRpm = config.idleRpm;
            curve.limitRpm = config.limitRpm;
            for (double rpm : {1500.0, 3000.0, 4500.0}) {
                DynoCurvePoint point;
                point.rpm = rpm;
                point.torqueNm = 300.0 - rpm * 0.01;
                point.powerW = point.torqueNm * rpm * 2.0 * pi / 60.0;
                curve.points.push_back(point);
            }
            curve.progress = 1.0;
            curve.complete = true;
            return curve;
        };
        const auto v8Curve = makeCurve("v8", "V8", v8);
        const auto fourCurve = makeCurve("inline4", "INLINE-4", inline4);
        const std::string cache = dynoCurveCacheCsv({v8Curve, fourCurve});
        DynoCurve parsed;
        check(parseDynoCurveCache(cache, "v8", v8, parsed) && parsed.complete && parsed.points.size() == 3
              && std::abs(parsed.points[1].torqueNm - 270.0) < 1e-6
              && std::abs(parsed.points[1].powerW - parsed.points[1].torqueNm * 3000.0 * 2.0 * pi / 60.0) < 1e-5
              && parsed.configFingerprint == dynoConfigFingerprint(v8),
              "dyno cache round-trip and engine filtering");
        check(parseDynoCurveCache(cache, "inline4", inline4, parsed) && parsed.points.size() == 3,
              "dyno cache second engine lookup");
        auto modified = v8;
        modified.limitRpm += 100.0;
        check(!parseDynoCurveCache(cache, "v8", modified, parsed), "dyno cache rejects changed engine config");
        check(!parseDynoCurveCache(cache, "unknown", v8, parsed), "dyno cache rejects unknown engine id");
        const auto rowStart = cache.find("\nv8,V8,");
        const auto rowEnd = rowStart == std::string::npos ? std::string::npos : cache.find('\n', rowStart + 1);
        check(rowStart != std::string::npos && rowEnd != std::string::npos, "dyno cache fixture layout");
        std::string row = cache.substr(rowStart + 1, rowEnd - rowStart - 1);
        const auto lastComma = row.rfind(',');
        check(lastComma != std::string::npos, "dyno cache power field");
        std::string tamperedRow = row.substr(0, lastComma + 1) + "999.0";
        const std::string tamperedPower = cache.substr(0, rowStart + 1) + tamperedRow + cache.substr(rowEnd);
        check(!parseDynoCurveCache(tamperedPower, "v8", v8, parsed), "dyno cache rejects inconsistent power");
        const auto rpmField = row.find(",1500,");
        check(rpmField != std::string::npos, "dyno cache RPM fixture");
        std::string swappedRow = row;
        swappedRow.replace(rpmField + 1, 4, "9999");
        const std::string swappedOrder = cache.substr(0, rowStart + 1) + swappedRow + cache.substr(rowEnd);
        check(!parseDynoCurveCache(swappedOrder, "v8", v8, parsed), "dyno cache rejects non-monotonic RPM");
        metric("dyno cache metric PS per kW", hkPerKw);
    }

    // Options validation and a short real sweep on the inline-four preset.
    {
        const auto four = loadConfig(file.parent_path() / "inline4.json");
        auto rejects = [&](DynoCurveOptions options) {
            try { (void)computeDynoCurve(four, "inline4", "INLINE-4", options); }
            catch (const std::invalid_argument&) { return true; }
            return false;
        };
        DynoCurveOptions badThreads;
        badThreads.threads = 0;
        DynoCurveOptions badBin;
        badBin.rpmBinWidth = 0.0;
        DynoCurveOptions badStop;
        badStop.stopRpm = four.idleRpm - 10.0;
        check(rejects(badThreads) && rejects(badBin) && rejects(badStop), "dyno curve option validation");

        std::atomic<bool> cancelled{true};
        DynoCurveOptions cancelOptions;
        cancelOptions.threads = 1;
        cancelOptions.stopRpm = 2400.0;
        const auto cancelledCurve = computeDynoCurve(four, "inline4", "INLINE-4", cancelOptions, &cancelled);
        check(!cancelledCurve.complete && cancelledCurve.cancelled && cancelledCurve.points.empty(),
              "dyno curve cancellation");

        DynoCurveOptions options;
        options.threads = 4;
        options.stopRpm = 2400.0;
        int progressCalls = 0;
        bool finalCompleteProgress = false;
        const auto partial = computeDynoCurve(four, "inline4", "INLINE-4", options, nullptr,
            [&](const DynoCurveProgress& progress) {
                ++progressCalls;
                if (progress.complete) finalCompleteProgress = true;
                for (const auto& point : progress.points)
                    check(std::isfinite(point.rpm) && point.rpm > 0.0 && std::isfinite(point.torqueNm)
                          && std::abs(point.powerW - point.torqueNm * point.rpm * 2.0 * pi / 60.0)
                                 <= 1e-9 * std::max(1.0, point.powerW),
                          "dyno progress point consistency");
            });
        check(partial.complete && !partial.cancelled && !partial.points.empty()
              && partial.configFingerprint == dynoConfigFingerprint(four)
              && partial.idleRpm == four.idleRpm && partial.limitRpm == four.limitRpm
              && progressCalls >= 1 && finalCompleteProgress
              && partial.progress == 1.0,
              "inline-four dyno sweep completion and progress");
        double previousRpm = 0.0;
        for (const auto& point : partial.points) {
            check(std::isfinite(point.rpm) && point.rpm > previousRpm && point.rpm <= 2500.0
                  && std::isfinite(point.torqueNm) && point.torqueNm > 50.0 && point.torqueNm < 350.0
                  && std::abs(point.powerW - point.torqueNm * point.rpm * 2.0 * pi / 60.0)
                     <= 1e-9 * std::max(1.0, point.powerW),
                  "inline-four dyno point physical consistency");
            previousRpm = point.rpm;
        }
        const auto* maxTorque = partial.maxTorquePoint();
        const auto* maxPower = partial.maxPowerPoint();
        check(maxTorque && maxPower && maxTorque->torqueNm > 180.0 && maxTorque->torqueNm < 260.0
              && maxPower->powerKw() > 20.0 && maxPower->powerKw() < 70.0
              && std::abs(maxPower->powerHk() - kilowattsToMetricHorsepower(maxPower->powerKw())) < 1e-9,
              "inline-four dyno partial sweep magnitudes");
        metric("inline4 partial dyno points", static_cast<double>(partial.points.size()));
        metric("inline4 partial dyno peak torque Nm", maxTorque ? maxTorque->torqueNm : 0.0);
        metric("inline4 partial dyno peak power kW", maxPower ? maxPower->powerKw() : 0.0);
        metric("inline4 partial dyno progress callbacks", static_cast<double>(progressCalls));
    }
}

void gaugeHelpers(const std::filesystem::path& v8File) {
    // Speed unit conversion is exact (1 mph = 1.609344 km/h); physics stays SI.
    check(std::abs(mphToKmh(60.0) - 96.56064) < 1e-12
          && std::abs(kmhToMph(100.0) - 62.13711922373339) < 1e-10
          && std::abs(kmhToMph(mphToKmh(123.456)) - 123.456) < 1e-12,
          "gauge speed unit conversion");

    // Sweep geometry: lower-left (135 deg screen space) clockwise 270 deg to
    // lower-right; values clamp to the dial without wrapping.
    check(speedometerAngleDeg(0.0) == gaugeSweepStartDeg
          && std::abs(speedometerAngleDeg(speedometerFullScaleKmh) - (gaugeSweepStartDeg + gaugeSweepDeg)) < 1e-12
          && std::abs(speedometerAngleDeg(160.0) - 270.0) < 1e-12
          && speedometerAngleDeg(-25.0) == gaugeSweepStartDeg
          && std::abs(speedometerAngleDeg(999.0) - (gaugeSweepStartDeg + gaugeSweepDeg)) < 1e-12
          && speedometerFraction(80.0) == 0.25
          && gaugeFraction(12.0, 0.0) == 0.0 && gaugeFraction(12.0, -5.0) == 0.0
          && gaugeAngleDeg(500.0, 1000.0) == 270.0,
          "gauge sweep angles and clamping");

    // Tachometer scale, redline zone and warning thresholds derive from each
    // preset's configured limit RPM rather than a V8-only constant.
    struct Expected { const char* id; double limit; double fullScale; };
    const Expected expected[] = {
        {"v8", 8250.0, 9000.0},
        {"inline6", 8100.0, 9000.0},
        {"boxer6", 9000.0, 10000.0},
        {"inline4", 7300.0, 8000.0},
        {"v8-single-intake", 8250.0, 9000.0},
    };
    for (const auto& item : expected) {
        const auto cfg = loadConfig(v8File.parent_path() / (std::string(item.id) + ".json"));
        check(std::abs(cfg.limitRpm - item.limit) < 1e-9 && cfg.idleRpm < cfg.limitRpm,
              "gauge preset limit RPM");
        const double fullScale = tachometerFullScaleRpm(cfg.limitRpm);
        const double limitFraction = tachometerLimitFraction(cfg.limitRpm);
        const double warningRpm = tachometerWarningRpm(cfg.limitRpm);
        check(fullScale == item.fullScale && fullScale > cfg.limitRpm
              && limitFraction > 0.85 && limitFraction < 1.0
              && warningRpm < cfg.limitRpm && warningRpm > cfg.idleRpm
              && warningRpm >= cfg.limitRpm - 750.0 - 1e-9,
              "gauge tachometer scale and redline derived from engine limit");
        check(!tachometerWarningActive(cfg.idleRpm, cfg.limitRpm)
              && tachometerWarningActive(warningRpm, cfg.limitRpm)
              && tachometerWarningActive(cfg.limitRpm, cfg.limitRpm)
              && std::string(limiterWarningLabel(3, warningRpm, cfg.limitRpm)) == "SHIFT UP"
              && std::string(limiterWarningLabel(0, cfg.limitRpm, cfg.limitRpm)) == "LIMITER"
              && std::string(limiterWarningLabel(-1, cfg.limitRpm, cfg.limitRpm)) == "LIMITER"
              && std::string(limiterWarningLabel(3, cfg.idleRpm, cfg.limitRpm)).empty(),
              "gauge limiter warning threshold and label");
    }
    check(tachometerFullScaleRpm(5000.0) == 6000.0
          && tachometerFullScaleRpm(8250.0) == 9000.0
          && std::abs(tachometerAngleDeg(4500.0, 8250.0) - 270.0) < 1e-12
          && std::abs(tachometerAngleDeg(9000.60, 8250.0) - (gaugeSweepStartDeg + gaugeSweepDeg)) < 1e-12
          && tachometerAngleDeg(8250.0, 8250.0) > 380.0
          && tachometerAngleDeg(99999.0, 8250.0) == gaugeSweepStartDeg + gaugeSweepDeg
          && std::abs(tachometerWarningRpm(8250.0) - 7590.0) < 1e-9
          && std::abs(tachometerWarningRpm(9000.0) - 8280.0) < 1e-9
          && std::abs(tachometerWarningRpm(7300.0) - 6716.0) < 1e-9
          && tachometerWarningRpm(100.0) == 0.0,
          "gauge tachometer sweep and margin bounds");
    metric("gauge V8 limit redline fraction", tachometerLimitFraction(8250.0));
    metric("gauge V8 warning RPM", tachometerWarningRpm(8250.0));
    metric("gauge 100 km/h mph", kmhToMph(100.0));
}

void mechanics(const std::filesystem::path& file) {
    const auto cfg = loadConfig(file);
    check(std::abs(cfg.displacement() - 0.0041634) < 1e-7, "V8 displacement");
    const auto g = geometry(cfg);
    check(g[0].firingAngle == 0 && g[4].firingAngle == pi / 2, "firing sequence");
    const auto tdc = slider(cfg, 0), bdc = slider(cfg, pi);
    check(std::abs(bdc.volume / tdc.volume - cfg.compression) < 1e-12, "compression ratio");
    for (double angle = 0; angle < cycle; angle += 0.071) {
        const auto s = slider(cfg, angle);
        const double length = std::hypot(s.pinAlongBank - s.journalAlongBank, s.journalAcrossBank);
        check(std::abs(length - cfg.rod) < 1e-14, "rod length");
        const double numerical = (slider(cfg, angle + 1e-5).volume - slider(cfg, angle - 1e-5).volume) / 2e-5;
        check(std::abs(numerical - s.volumeDerivative) < 1e-12, "pressure torque derivative");
        check(valveLift(cfg.intake, angle) <= cfg.intake.lift, "valve lift limit");
    }
    const auto temporary = std::filesystem::current_path() / "roundtrip-test.json";
    saveConfig(cfg, temporary);
    const auto restored = loadConfig(temporary);
    std::filesystem::remove(temporary);
    check(restored.firingOrder == cfg.firingOrder && restored.displacement() == cfg.displacement(), "configuration round trip");
    check(restored.intakeCamRetard == cfg.intakeCamRetard && restored.camRampEndRpm == cfg.camRampEndRpm,
          "cam phasing configuration round trip");
    auto thermal = cfg;
    thermal.gasModel = 1;
    check(parseConfig(configJson(thermal)).gasModel == 1, "thermal gas model configuration round trip");
    check(parseConfig("{}").gasModel == 0, "legacy configuration selects the constant gas model");
    bool invalidGas = false;
    try { (void)parseConfig("{\"gas_model\":0.5}"); }
    catch (const std::invalid_argument&) { invalidGas = true; }
    check(invalidGas, "invalid gas model rejected");
    thermal.intakeLayout = 2;
    thermal.intakeFlapLoss = 3;
    const auto dual = parseConfig(configJson(thermal));
    check(dual.intakeBranches()==2 && dual.intakePlenums()==2 && dual.intakeFlapLoss==3,
          "intake network configuration round trip");
    bool invalidLayout = false;
    try { (void)parseConfig("{\"intake_layout\":1.5}"); }
    catch (const std::invalid_argument&) { invalidLayout = true; }
    check(invalidLayout && parseConfig("{}").intakeBranches()==1,"legacy and invalid intake layouts");
    const auto four = loadConfig(file.parent_path() / "inline4.json");
    check(four.banks.size() == 4 && geometry(four)[2].firingAngle == pi, "inline-four configuration");
    const auto six = loadConfig(file.parent_path() / "inline6.json");
    const auto sixGeometry = geometry(six);
    bool inlineStations = sixGeometry.size() == 6;
    bool inlinePhases = sixGeometry.size() == 6;
    for (std::size_t i = 0; i < sixGeometry.size(); ++i) {
        const double expectedStation = six.cylinderSpacing * (static_cast<double>(i) - 2.5);
        inlineStations = inlineStations && std::abs(sixGeometry[i].station - expectedStation) < 1e-12
                         && sixGeometry[i].bankAngle == 0.0;
        if (i < six.firingOrder.size()) {
            const auto& firing = sixGeometry[static_cast<std::size_t>(six.firingOrder[i] - 1)];
            inlinePhases = inlinePhases && std::abs(firing.firingAngle - cycle * static_cast<double>(i) / 6.0) < 1e-12;
        }
    }
    check(six.firingOrder.size() == 6 && six.banks.size() == 6 && six.bankAngle == 0
          && std::abs(six.displacement() - 0.003246) < 2e-5
          && six.banks[0] == 0 && six.banks[5] == 1 && six.intakeBranches() == 2,
          "inline-six configuration dimensions and twin exhaust groups");
    check(inlineStations && inlinePhases, "inline-six uniform cylinder row and even firing phases");
    const auto boxer = loadConfig(file.parent_path() / "boxer6.json");
    const auto boxerGeometry = geometry(boxer);
    bool boxerPhases = boxerGeometry.size() == 6;
    bool boxerOpposed = boxerGeometry.size() == 6;
    for (std::size_t i = 0; i < boxerGeometry.size(); ++i) {
        boxerOpposed = boxerOpposed
            && std::abs(boxerGeometry[i].bankAngle - (i < 3 ? -0.5 * pi : 0.5 * pi)) < 1e-12;
        if (i < boxer.firingOrder.size()) {
            const auto& firing = boxerGeometry[static_cast<std::size_t>(boxer.firingOrder[i] - 1)];
            boxerPhases = boxerPhases && std::abs(firing.firingAngle - cycle * static_cast<double>(i) / 6.0) < 1e-12;
        }
    }
    const double boxerBankSpacing = std::abs(boxerGeometry[1].station - boxerGeometry[0].station);
    check(boxer.firingOrder.size() == 6 && boxer.banks.size() == 6 && boxer.bankAngle == 180
          && std::abs(boxer.displacement() - 0.003996) < 2e-5
          && boxer.banks[0] == 0 && boxer.banks[5] == 1 && boxer.intakeBranches() == 2
          && std::abs(boxerBankSpacing - boxer.cylinderSpacing) < 1e-12,
          "boxer-six dimensions, opposed banks and twin exhaust groups");
    check(boxerOpposed && boxerPhases, "boxer-six horizontal banks and even firing phases");
    const auto testExecutable = file.parent_path().parent_path() / "kinetra_test.exe";
    bool presetCatalog = enginePresets.size() == 5;
    for (const auto& preset : enginePresets) {
        try {
            const auto selected = loadConfig(engineConfigPath(testExecutable, preset.id));
            presetCatalog = presetCatalog && !preset.label.empty() && selected.banks.size() >= 4;
        } catch (...) {
            presetCatalog = false;
        }
    }
    bool unknownPresetRejected = false;
    try { (void)engineConfigPath(testExecutable, "unknown-engine"); }
    catch (const std::invalid_argument&) { unknownPresetRejected = true; }
    check(presetCatalog && unknownPresetRejected, "engine preset catalog resolves every selectable engine");
    metric("V8 displacement m3", cfg.displacement());
    metric("inline-six displacement m3", six.displacement());
    metric("boxer-six displacement m3", boxer.displacement());
}

void exhaustPipeThermalGeometry(const EngineConfig& base) {
    for (int crossover : {0, 1, 2}) {
        EngineConfig cfg = base;
        cfg.crossover = crossover;
        Engine engine(cfg);
        int resonators = 0, ducts = 0;
        for (std::size_t p = 0; p < engine.pipes().size(); ++p) {
            const auto role = engine.locations()[p].role;
            if (role != PipeRole::resonator && role != PipeRole::crossover) continue;
            if (role == PipeRole::resonator) ++resonators; else ++ducts;
            const auto& pipe = engine.pipes()[p];
            for (const auto& cell : pipe.cells()) {
                check(cell.heat > 0 && cell.drag > 0,
                      "resonator/crossover pipe lacks exhaust wall heat transfer and friction");
                check(std::abs(cell.wallTemperature - cfg.wallTemperature) < 1e-12,
                      "resonator/crossover wall temperature left at unconfigured default");
            }
        }
        check(resonators == 2 && ducts == (crossover == 0 ? 0 : (crossover == 1 ? 1 : 2)),
              "resonator/crossover pipe count");
    }
}

Primitive exactSod(double x) {
    const double xi = (x - 0.5) / 0.2;
    constexpr double p = 0.3031301781, u = 0.9274526200, g = gammaGas;
    const double a = std::sqrt(g), starRho = std::pow(p, 1 / g);
    if (xi < -a) return {1, 0, 1, 1};
    if (xi < u - std::sqrt(g * p / starRho)) {
        const double velocity = 2 * (a + xi) / (g + 1);
        const double ratio = 1 - (g - 1) * velocity / (2 * a);
        return {std::pow(ratio, 2 / (g - 1)), velocity, std::pow(ratio, 2 * g / (g - 1)), 1};
    }
    if (xi < u) return {starRho, u, p, 1};
    if (xi < 1.752155732) return {0.2655737117, u, p, 0};
    return {0.125, 0, 0.1, 0};
}

void sod() {
    constexpr int n = 400;
    Pipe tube(1, n, 1, {1, 0, 1, 1});
    for (int i = n / 2; i < n; ++i) tube.set(i, {0.125, 0, 0.1, 0});
    const auto before = tube.integral();
    tube.advance(0.2);
    const auto after = tube.integral();
    double density{}, pressure{}, velocity{};
    for (int i = 0; i < n; ++i) {
        const auto exact = exactSod((i + 0.5) / n), got = tube.at(i);
        density += std::abs(got.rho - exact.rho) / n;
        pressure += std::abs(got.p - exact.p) / n;
        velocity += std::abs(got.u - exact.u) / n;
    }
    metric("Sod density L1", density);
    metric("Sod pressure L1", pressure);
    metric("Sod velocity L1", velocity);
    metric("Sod relative mass drift", std::abs(after.mass / before.mass - 1));
    metric("Sod relative energy drift", std::abs(after.energy / before.energy - 1));
    check(density < 0.006 && pressure < 0.006 && velocity < 0.015, "Sod exact solution");
    check(std::abs(after.mass - before.mass) < 1e-12 && std::abs(after.energy - before.energy) < 1e-12, "Sod conservation");
    check(tube.rejectedSteps == 0 && tube.firstOrderSteps == 0, "Sod positivity");
}

constexpr Primitive air{atmosphere / (gasR * roomTemperature), 0, atmosphere, 1};

struct Mode { double error, phase, amplitude; };

Mode acousticMode(int n, double cfl, bool closed, Primitive background = air, bool variable = false) {
    Pipe pipe(1, n, 1, background, variable);
    if (!closed) pipe.left.type = pipe.right.type = BoundaryType::periodic;
    const double c = background.soundSpeed(variable);
    const double k = (closed ? 1 : 2) * pi;
    const double duration = (closed ? 2 : 1) / c;
    constexpr double amplitude = 0.5;
    for (int i = 0; i < n; ++i) {
        const double perturbation = amplitude * std::cos(k * (i + 0.5) * pipe.dx());
        pipe.set(i, {background.rho + perturbation / (c * c), closed ? 0 : perturbation / (background.rho * c),
                     background.p + perturbation, background.freshFraction});
    }
    double clock = 0;
    while (clock < duration) {
        const double dt = std::min(duration - clock, pipe.stableStep(cfl));
        check(pipe.stage(dt), "acoustic stability");
        pipe.commit();
        clock += dt;
    }
    double error{}, cosine{}, sine{};
    for (int i = 0; i < n; ++i) {
        const double x = k * (i + 0.5) * pipe.dx();
        const double value = (pipe.at(i).p - background.p) / amplitude;
        error += std::pow(value - std::cos(x), 2) / n;
        cosine += 2 * value * std::cos(x) / n;
        sine += 2 * value * std::sin(x) / n;
    }
    return {std::sqrt(error), std::atan2(sine, cosine), std::hypot(cosine, sine)};
}

void thermalGas() {
    constexpr double temperatures[]{300,600,1000,1500,2500,3500};
    constexpr double airCv[]{716.47,763.24,855.66,923.02,989.53,1021.54};
    constexpr double productCv[]{778.10,861.02,983.27,1081.97,1178.35,1217.25};
    for (int i=0;i<6;++i) {
        check(std::abs(caloricGas(1).cv(temperatures[i])/airCv[i]-1)<0.023, "air heat capacity reference");
        check(std::abs(caloricGas(0).cv(temperatures[i])/productCv[i]-1)<0.034, "product heat capacity reference");
    }
    for (double fresh : {0.0, 0.4, 1.0}) {
        const auto gas = caloricGas(fresh);
        for (double temperature : {10.0, 293.15, 429.99, 430.01, 950.0, 2000.0, 6000.0, 16000.0}) {
            const double u = gas.energy(temperature);
            check(std::abs(gas.temperature(u)/temperature-1)<1e-12, "sensible energy inversion");
            check(std::abs(gas.temperature(u+gas.r*temperature,true)/temperature-1)<1e-12, "enthalpy inversion");
            const Primitive initial{0.7,210,0.7*gas.r*temperature,fresh};
            const auto back = primitive(conservative(initial,true),true);
            check(std::abs(back.p/initial.p-1)<1e-12 && std::abs(back.freshFraction-fresh)<1e-14,
                  "thermal primitive and conservative round trip");
        }
    }

    const auto gas=caloricGas(0.52);
    constexpr double initialT=320, ratio=12.5;
    const auto entropyError=[&](int steps) {
        double u=gas.energy(initialT);
        const double stepRatio=std::pow(ratio,1.0/steps);
        for(int i=0;i<steps;++i) u=adiabaticEnergy(u,gas,stepRatio);
        constexpr int subdivisions=4096;
        const double span=(gas.temperature(u)-initialT)/subdivisions;
        double sum=0;
        for(int i=0;i<subdivisions;++i) {
            const double t=initialT+(i+0.5)*span;
            sum+=gas.cv(t)/t;
        }
        return std::abs(sum*span/(gas.r*std::log(ratio))-1);
    };
    const double coarse=entropyError(64), fine=entropyError(256);
    metric("thermal adiabatic relative entropy error",fine);
    check(fine<2e-6 && coarse/fine>11, "second-order thermal adiabatic work");

    const auto exhaust=caloricGas(0);
    const Primitive hot{atmosphere/(exhaust.r*1500),0,atmosphere,0};
    const auto wave=acousticMode(128,0.44,false,hot,true);
    metric("hot product acoustic normalized RMS",wave.error);
    check(wave.error<0.008 && wave.amplitude>0.995, "temperature-dependent acoustic propagation");
    const Primitive low{hot.rho*0.25,0,hot.p*0.25,0};
    const double rate=orifice(hot,low,0.001,true);
    check(rate>0 && rate==-orifice(low,hot,0.001,true)
          && rate==orifice(hot,{low.rho/2,0,low.p/2,0},0.001,true), "thermal orifice choking and reversal");

    constexpr double speed=120,temperature=1400;
    Pipe contact(1,128,1,{atmosphere/(exhaust.r*temperature),speed,atmosphere,0},true);
    contact.left.type=contact.right.type=BoundaryType::periodic;
    for(int i=0;i<contact.size()/2;++i)
        contact.set(i,{atmosphere/(gasR*temperature),speed,atmosphere,1});
    const auto freshBefore=contact.integral().fresh;
    contact.advance(0.25/speed);
    double pressureError=0;
    for(int i=0;i<contact.size();++i)
        pressureError=std::max(pressureError,std::abs(contact.at(i).p-atmosphere));
    metric("isothermal mixture contact pressure error Pa",pressureError);
    check(pressureError<1e-5 && std::abs(contact.integral().fresh/freshBefore-1)<1e-12,
          "advected isothermal mixture preserves pressure and fresh-air mass");

    for (bool diluteFresh : {false,true}) {
        const auto mixture=[diluteFresh](double density,double dilute) {
            const double fraction=dilute/density;
            return Primitive{density,0,atmosphere,diluteFresh?fraction:1-fraction};
        };
        const auto middle=mixture(1.1,0.001);
        const auto gradients=slope(mixture(1,0.01),middle,mixture(1.2,0.02),true);
        for(double side : {-0.5,0.5}) {
            const auto face=reconstruct(middle,gradients,side,true);
            const double dilute=face.rho*(diluteFresh?face.freshFraction:1-face.freshFraction);
            check(std::abs(dilute-0.001)<1e-14,"dilute constituent stays at its local density minimum");
        }
    }
}

double reflected(BoundaryType type) {
    Pipe pipe(1, 240, 1, air);
    pipe.right.type = type;
    const double c = air.soundSpeed();
    for (int i = 0; i < pipe.size(); ++i) {
        const double x = (i + 0.5) * pipe.dx();
        const double p = 30 * std::exp(-std::pow((x - 0.55) / 0.07, 2));
        pipe.set(i, {air.rho + p / (c * c), p / (air.rho * c), air.p + p, 1});
    }
    pipe.advance(0.85 / c);
    return (pipe.at(144).p - air.p) / 30;
}

void acoustics() {
    const auto coarse = acousticMode(64, 0.44, false);
    const auto fine = acousticMode(128, 0.44, false);
    const auto lowDt = acousticMode(128, 0.055, false);
    const auto middleDt = acousticMode(128, 0.22, false);
    const auto closed = acousticMode(128, 0.44, true);
    metric("acoustic normalized RMS 64 cells", coarse.error);
    metric("acoustic normalized RMS 128 cells", fine.error);
    metric("acoustic observed spatial convergence order", std::log2(coarse.error / fine.error));
    metric("acoustic phase error rad per period", fine.phase);
    metric("acoustic amplitude retained", fine.amplitude);
    metric("timestep sweep phase delta rad", std::abs(fine.phase - lowDt.phase));
    const double temporalOrder = std::log2(std::abs(fine.phase-lowDt.phase)/std::abs(middleDt.phase-lowDt.phase));
    metric("acoustic temporal order estimate",temporalOrder);
    metric("closed-closed fundamental period return RMS", closed.error);
    check(fine.error < 0.008 && coarse.error / fine.error > 2.5, "smooth acoustic convergence");
    check(std::abs(fine.phase - lowDt.phase) < 0.003 && fine.amplitude > 0.995, "acoustic dispersion or dissipation");
    check(temporalOrder>1.6&&temporalOrder<2.8,"Runge–Kutta time convergence");
    check(closed.error < 0.006, "closed pipe resonance");
    const double wall = reflected(BoundaryType::wall);
    const double release = reflected(BoundaryType::pressureRelease);
    const double matched = reflected(BoundaryType::anechoic);
    metric("wall reflected pulse fraction", wall);
    metric("pressure-release reflected pulse fraction", release);
    metric("anechoic reflected pulse fraction", matched);
    check(wall > 0.92 && release < -0.92 && std::abs(matched) < 0.01, "pulse reflection / radiation boundary");
    for (double frequency : {300.0,3000.0}) {
        constexpr double radius=0.031, dt=2e-6;
        const double tau=2*0.6133*radius/air.soundSpeed();
        double incoming=0, sine=0, cosine=0;
        const int count=static_cast<int>(10/(frequency*dt));
        for(int i=0;i<count;++i) {
            const double phase=2*pi*frequency*i*dt;
            auto w=air;
            w.p+=2*std::sin(phase);
            incoming=reflectedPressure(incoming,w,air,1,radius,dt);
            if(i>=count/2) { sine+=incoming*std::sin(phase); cosine+=incoming*std::cos(phase); }
        }
        const double amplitude=2*std::hypot(sine,cosine)/(count-count/2);
        const double exact=1/std::sqrt(1+std::pow(2*pi*frequency*tau,2));
        metric(frequency<1000?"300 Hz radiation reflection magnitude":"3 kHz radiation reflection magnitude",amplitude);
        check(std::abs(amplitude-exact)<0.002,"outlet radiation impedance");
    }
}

// Measure dissipation and dispersion of the production pipe integrator.
// One full transit of a periodic, lossless duct returns every integer mode
// to its initial phase in the linear acoustic solution.
void acousticBandwidth() {
    constexpr double length = 1.6;
    constexpr double soundSpeed = 480.0;
    constexpr double pressureAmplitude = 0.5;
    const Primitive background{1.4 * atmosphere / (soundSpeed * soundSpeed),
                               0, atmosphere, 0};
    std::cout << "dx_m,frequency_hz,cells_per_wavelength,amplitude_db,phase_deg\n";
    for (const int cells : {80, 160, 320, 640}) {
        for (const int mode : {1, 2, 4, 8, 12, 16, 24, 32}) {
            Pipe pipe(length, cells, 1, background);
            pipe.left.type = pipe.right.type = BoundaryType::periodic;
            const double c = background.soundSpeed();
            const double k = 2 * pi * mode / length;
            for (int i = 0; i < cells; ++i) {
                const double p = pressureAmplitude * std::cos(k * (i + 0.5) * pipe.dx());
                pipe.set(i, {background.rho + p / (c * c),
                             p / (background.rho * c), background.p + p, 0});
            }
            const double duration = length / c;
            double time = 0;
            while (time < duration) {
                const double dt = std::min(duration - time, pipe.stableStep());
                check(pipe.stage(dt, true, StepLimit::prepareNext), "bandwidth probe stability");
                pipe.commit();
                time += dt;
            }
            double cosine = 0, sine = 0;
            for (int i = 0; i < cells; ++i) {
                const double phase = k * (i + 0.5) * pipe.dx();
                const double p = (pipe.at(i).p - background.p) / pressureAmplitude;
                cosine += 2 * p * std::cos(phase) / cells;
                sine += 2 * p * std::sin(phase) / cells;
            }
            const double amplitude = std::hypot(cosine, sine);
            const double phaseDegrees = std::atan2(sine, cosine) * 180 / pi;
            check(std::isfinite(amplitude) && std::isfinite(phaseDegrees),
                  "finite bandwidth probe");
            if (cells == 640 && mode == 1) {
                check(amplitude > 0.995 && std::abs(phaseDegrees) < 0.1,
                      "resolved lossless acoustic mode");
            }
            std::cout << pipe.dx() << ',' << c * mode / length << ','
                      << static_cast<double>(cells) / mode << ','
                      << 20 * std::log10(std::max(amplitude, 1e-30)) << ','
                      << phaseDegrees << '\n';
        }
    }
}

void acousticWaveguide(const EngineConfig& cfg) {
    constexpr int rate = 96000;
    constexpr double temperature = 573.15;
    const double c = std::sqrt(gammaGas * gasR * temperature);
    constexpr double diameter = 0.045;
    const double z = AcousticNetwork::impedance(diameter, temperature);
    // Measure both gain and phase of lossless propagation between matched
    // terminations, with different physical lengths and sampling delays.
    for (double length : {0.34, 1.24}) {
        for (double frequency : {300.0, 1200.0, 2400.0, 4000.0}) {
            AcousticNetwork network(rate);
            const int source = network.junction(), end = network.junction();
            network.tube(source, end, length, diameter, temperature, false);
            network.setSource(end, 0, 1 / z);
            network.validate();
            std::complex<double> measured{};
            const double flow = 1e-5, omega = 2 * pi * frequency;
            for (int i = 0; i < rate / 10; ++i) {
                const double phase = omega * i / rate;
                network.setSource(source, flow * std::cos(phase), 1 / z);
                network.step();
                if (i >= rate / 20) measured += network.pressure(end) * std::exp(std::complex<double>{0, -phase});
            }
            measured *= 2.0 / (rate / 20);
            const auto target = 0.5 * z * flow * std::exp(std::complex<double>{0, -omega * length / c});
            const auto relative = measured / target;
            const double lossDb = 20 * std::log10(std::abs(relative)), phaseDegrees = std::arg(relative) / degrees;
            std::cout << "matched tube L=" << length << " f=" << frequency
                      << " amplitude error dB=" << lossDb << " phase error deg=" << phaseDegrees << '\n';
            check(std::abs(lossDb) < 0.05 && std::abs(phaseDegrees) < 1,
                  "lossless waveguide transfer");
        }
    }

    // Thin viscothermal boundary-layer attenuation/phase reference. The
    // shelf design is anchored at 2 kHz; validate the neighboring band too.
    for (double length : {0.34, 1.24}) {
        for (double frequency : {300.0, 1200.0, 2000.0, 4000.0}) {
            AcousticNetwork network(rate);
            const int source = network.junction(), end = network.junction();
            network.tube(source, end, length, diameter, temperature, true);
            network.setSource(end, 0, 1 / z);
            network.validate();
            const double rho = atmosphere / (gasR * temperature);
            const double viscosity = 1.81e-5 * std::pow(temperature / 293.15, 0.7);
            const double alpha = std::sqrt(pi * frequency * viscosity / rho) *
                (1 + (gammaGas - 1) / std::sqrt(0.71)) / (diameter * 0.5 * c);
            const double flow = 1e-5, omega = 2 * pi * frequency;
            std::complex<double> measured{};
            for (int i = 0; i < rate / 10; ++i) {
                const double phase = omega * i / rate;
                network.setSource(source, flow * std::cos(phase), 1 / z);
                network.step();
                if (i >= rate / 20) measured += network.pressure(end) * std::exp(std::complex<double>{0, -phase});
            }
            measured *= 2.0 / (rate / 20);
            const auto target = 0.5 * z * flow *
                std::exp(std::complex<double>{-alpha * length, -(omega / c + alpha) * length});
            const auto relative = measured / target;
            const double errorDb = 20 * std::log10(std::abs(relative)), phaseDegrees = std::arg(relative) / degrees;
            std::cout << "viscothermal L=" << length << " f=" << frequency
                      << " amplitude error dB=" << errorDb << " phase error deg=" << phaseDegrees << '\n';
            check(std::abs(errorDb) < 1 && std::abs(phaseDegrees) < 10, "viscothermal loss approximation");
            if (frequency == 2000)
                check(std::abs(errorDb) < 0.01 && std::abs(phaseDegrees) < 0.1, "viscothermal anchor");
        }
    }

    {
        AcousticNetwork network(rate);
        const int source = network.junction(), resistance = network.resistance(), end = network.junction();
        network.tube(source, resistance, 0.34, diameter, temperature, false);
        network.tube(resistance, end, 0.34, diameter, temperature, false);
        network.setResistance(resistance, z);
        network.setSource(end, 0, 1 / z);
        network.validate();
        double emitted{}, received{}, reflected{};
        for (int i = 0; i < rate / 20; ++i) {
            const double p = i < 32 ? std::sin(pi * i / 32.0) : 0;
            network.setSource(source, 2 * p / z, 1 / z);
            network.step();
            emitted += p * p / z;
            received += std::pow(network.pressure(end), 2) / z;
            reflected += std::pow(network.pressure(source) - p, 2) / z;
        }
        metric("waveguide series loss energy fraction", 1 - (received + reflected) / emitted);
        check(std::abs(received / emitted - 4.0 / 9) < 1e-5 &&
              std::abs(reflected / emitted - 1.0 / 9) < 1e-5, "passive series resistance balance");
    }

    // Parallel area junction: match all three ducts and compare the outgoing
    // energy fractions to analytical pressure-wave scattering coefficients.
    {
        AcousticNetwork network(rate);
        const int source = network.junction(), junction = network.junction();
        const int end1 = network.junction(), end2 = network.junction();
        const double z2 = AcousticNetwork::impedance(0.06, temperature);
        const double z3 = AcousticNetwork::impedance(0.035, temperature);
        network.tube(source, junction, 0.34, diameter, temperature, false);
        network.tube(junction, end1, 0.24, 0.06, temperature, false);
        network.tube(junction, end2, 0.28, 0.035, temperature, false);
        network.setSource(end1, 0, 1 / z2);
        network.setSource(end2, 0, 1 / z3);
        network.validate();
        double emitted{}, received1{}, received2{}, reflected{};
        for (int i = 0; i < rate / 20; ++i) {
            const double p = i < 32 ? std::sin(pi * i / 32.0) : 0;
            network.setSource(source, 2 * p / z, 1 / z);
            network.step();
            emitted += p * p / z;
            const double backward = network.pressure(source) - p;
            reflected += backward * backward / z;
            received1 += std::pow(network.pressure(end1), 2) / z2;
            received2 += std::pow(network.pressure(end2), 2) / z3;
        }
        const double residual = std::abs((reflected + received1 + received2) / emitted - 1);
        const double transmit = 2 / z / (1 / z + 1 / z2 + 1 / z3);
        metric("waveguide area-junction energy residual", residual);
        check(residual < 1e-5 && std::abs(received1 / emitted - transmit * transmit * z / z2) < 1e-5 &&
              std::abs(received2 / emitted - transmit * transmit * z / z3) < 1e-5,
              "lossless area scattering and energy balance");
    }

    // Collector compliance: use a matched duct so the analytical node
    // impedance is 1/(Y+j*w*C), with no returning wave.
    {
        AcousticNetwork network(rate);
        const double volume = 0.0011, compliance = volume / (gammaGas * atmosphere);
        const int collector = network.junction(volume), end = network.junction();
        network.tube(collector, end, 0.34, diameter, temperature, false);
        network.setSource(end, 0, 1 / z);
        network.validate();
        constexpr double frequency = 500, flow = 0.00001;
        std::complex<double> measured{};
        for (int i = 0; i < rate / 5; ++i) {
            const double phase = 2 * pi * frequency * i / rate;
            network.setSource(collector, flow * std::cos(phase));
            network.step();
            if (i >= rate / 10) measured += network.pressure(collector) * std::exp(std::complex<double>{0, -phase});
        }
        measured *= 2.0 / (rate / 10);
        const auto target = flow / std::complex<double>{1 / z, 2 * pi * frequency * compliance};
        metric("waveguide collector relative complex error", std::abs(measured / target - 1.0));
        check(std::abs(measured / target - 1.0) < 0.001, "collector compliance response");
    }

    // Quarter-wave resonance shifts with physical tube length and temperature.
    // Impulse response is measured with the causal radiation load.
    for (double length : {1.0, 1.2}) {
        for (double gasTemperature : {293.15, 586.3}) {
            AcousticNetwork network(rate);
            const double speed = std::sqrt(gammaGas * gasR * gasTemperature);
            constexpr double radius = 0.0355;
            const int source = network.junction(), end = network.radiation(radius, speed);
            network.tube(source, end, length, 2 * radius, gasTemperature, false);
            network.validate();
            std::vector<double> impulse(rate * 2);
            for (int i = 0; i < static_cast<int>(impulse.size()); ++i) {
                network.setSource(source, i == 0 ? 1e-5 : 0);
                network.step();
                impulse[i] = network.outletFlow(end);
            }
            const double target = speed / (4 * (length + 0.6133 * radius));
            double bestFrequency{}, bestMagnitude{};
            for (double f = target * 0.94; f < target * 1.06; f += 0.25) {
                std::complex<double> response{};
                const auto rotation = std::exp(std::complex<double>{0, -2 * pi * f / rate});
                std::complex<double> phasor{1, 0};
                for (const double value : impulse) {
                    response += value * phasor;
                    phasor *= rotation;
                }
                if (std::abs(response) > bestMagnitude) {
                    bestMagnitude = std::abs(response);
                    bestFrequency = f;
                }
            }
            std::cout << "waveguide quarter-wave L=" << length << " T=" << gasTemperature
                      << " predicted=" << target << " measured=" << bestFrequency << '\n';
            check(std::abs(bestFrequency / target - 1) < 0.02, "waveguide resonance scaling");
        }
    }

    // Full topology, zero excitation and finite response to real-valued valve
    // pulses. The production engine can have one or two banks.
    ExhaustWaveguide guide(cfg, rate, 700, 500);
    std::array<double, EngineState::maxAcousticCylinders> mass{}, lift{};
    std::array<double, 2> outlet{};
    for (int i = 0; i < 1000; ++i) {
        const auto value = guide.process(mass, lift, outlet);
        check(value[0] == 0 && value[1] == 0, "silent waveguide without excitation");
    }
    double peak{};
    for (int i = 0; i < rate; ++i) {
        mass[0] = i < 100 ? 0.01 * std::sin(pi * i / 100) : 0;
        lift[0] = i < 100 ? 0.004 : 0;
        const auto value = guide.process(mass, lift, outlet);
        check(std::isfinite(value[0]) && std::isfinite(value[1]), "finite waveguide impulse response");
        peak = std::max({peak, std::abs(value[0]), std::abs(value[1])});
        if (cfg.banks.back() == 0 && std::find(cfg.banks.begin(), cfg.banks.end(), 1) == cfg.banks.end())
            check(value[1] == 0, "inactive bank is silent");
        if (i < rate / 10000) check(value[0] == 0 && value[1] == 0, "causal waveguide impulse response");
    }
    check(peak > 1e-8, "waveguide transmits valve flow");
    std::cout << "Validation passed\n";
}

void geometryFlow() {
    const double forward = orifice(air, {air.rho * 0.4, 0, air.p * 0.4, 1}, 0.001);
    const double harder = orifice(air, {air.rho * 0.2, 0, air.p * 0.2, 1}, 0.001);
    const double analytical = 0.001 * air.p * std::sqrt(gammaGas / (gasR * roomTemperature))
                            * std::pow(2 / (gammaGas + 1), (gammaGas + 1) / (2 * (gammaGas - 1)));
    metric("choked flow kg/s", forward);
    check(std::abs(forward - analytical) < 1e-12 && forward == harder, "choked flow");

    constexpr int n = 100;
    Pipe pipe(1, n, 1, air);
    std::vector<double> area(n + 1);
    for (int i = 0; i <= n; ++i) area[i] = 1 + 0.35 * std::cos(2 * pi * i / n);
    pipe.setGeometry(area);
    pipe.advance(0.002);
    double maximum{};
    for (int i = 0; i < n; ++i) maximum = std::max(maximum, std::abs(pipe.at(i).u));
    metric("varying area equilibrium max velocity m/s", maximum);
    check(maximum < 1e-11, "varying area equilibrium");

    auto isentropic = [](double a) {
        const auto relation = [](double mach) {
            return std::pow((2.0 / (gammaGas + 1)) * (1 + 0.2 * mach * mach), 3) / mach;
        };
        double lo = 0.001, hi = 1.0;
        for (int i = 0; i < 50; ++i) {
            const double mid = (lo + hi) / 2;
            if (relation(mid) > a / 0.33) lo = mid;
            else hi = mid;
        }
        const double mach = (lo + hi) / 2;
        const double ratio = 1 / (1 + 0.2 * mach * mach);
        const double temperature = roomTemperature * ratio;
        const double pressure = atmosphere * std::pow(ratio, 3.5);
        return Primitive{pressure / (gasR * temperature), mach * std::sqrt(gammaGas * gasR * temperature), pressure, 1};
    };
    for (int i = 0; i < n; ++i) pipe.set(i, isentropic((area[i] + area[i + 1]) / 2));
    pipe.left = {BoundaryType::ambient, isentropic(area.front())};
    pipe.right = {BoundaryType::ambient, isentropic(area.back())};
    const double reference = forward * 330;
    pipe.advance(0.006);
    double error{};
    for (int i = 3; i < n - 3; ++i) {
        const auto w = pipe.at(i);
        error = std::max(error, std::abs(w.rho * w.u * (area[i] + area[i + 1]) / (2 * reference) - 1));
    }
    metric("isentropic nozzle max mass-flow relative error", error);
    check(error < 0.018, "isentropic variable-area nozzle");
}

void expansion() {
    Pipe tube(1,160,1,{1,-2,0.4,1});
    for(int i=80;i<tube.size();++i) tube.set(i,{1,2,0.4,0});
    const auto initial=tube.integral();
    tube.advance(0.06);
    const auto final=tube.integral();
    check(std::abs(final.mass-initial.mass)<1e-12&&std::abs(final.energy-initial.energy)<1e-12,"expansion conservation");
    const auto trough=tube.at(79);
    metric("double-rarefaction minimum central density",trough.rho);
    metric("double-rarefaction minimum central pressure",trough.p);
    check(trough.rho>0&&trough.rho<0.15&&trough.p>0&&trough.p<0.045,"strong expansion positivity");
}

void preparedStepLimit(bool thermal = false) {
    Pipe pipe(0.22, 11, 0.003, {1.2, 0, atmosphere, 0.7},thermal);
    const std::vector<double> areas{0.003,0.003,0.003,0.0025,0.002,0.002,0.002,0.0025,0.003,0.003,0.003,0.003};
    pipe.setGeometry(areas, 0.04, 100, 520);
    pipe.set(10, {1.3, 240, 160000, 0.6});
    auto verify = [&] {
        Pipe fresh = pipe;
        fresh.replaceState(pipe.state());
        check(std::abs(pipe.stableStep(0.25) / fresh.stableStep(0.25) - 1) < 2e-15, "prepared CFL vs direct scan");
    };
    auto verifyStep = [&](double dt, bool linear) {
        Pipe fresh = pipe;
        fresh.replaceState(pipe.state());
        check(pipe.stage(dt, linear, StepLimit::prepareNext), "cached primitive step");
        check(fresh.stage(dt, linear, StepLimit::prepareNext), "fresh primitive step");
        auto identical = [](Gas a, Gas b) {
            return a.mass == b.mass && a.momentum == b.momentum && a.energy == b.energy && a.fresh == b.fresh;
        };
        check(identical(pipe.fluxLeft(), fresh.fluxLeft()) && identical(pipe.fluxRight(), fresh.fluxRight())
              && pipe.wallHeat() == fresh.wallHeat(), "cached primitive flux and heat parity");
        pipe.commit();
        fresh.commit();
        for (int i = 0; i < pipe.size(); ++i)
            check(identical(pipe.state()[i], fresh.state()[i]), "cached primitive state parity");
        verify();
    };
    for (int step = 0; step < 12; ++step) {
        const double dt = pipe.stableStep() * 0.75;
        verifyStep(dt, true);
    }

    pipe.set(0, {0.6, -320, 180000, 0.3});
    verify();
    verifyStep(pipe.stableStep() * 0.5, false);
    pipe.right = {BoundaryType::prescribed, {}, {1e9, 0, 1e9, 0}};
    check(!pipe.stage(pipe.stableStep() * 0.5, true, StepLimit::prepareNext), "primitive cache rejected trial");
    pipe.right = Boundary{};
    verifyStep(pipe.stableStep() * 0.5, true);
    pipe.setGeometry(areas, 0.04, 1e7, 520);
    verify();
}

void workerParity(const EngineConfig& cfg) {
    Engine serial(cfg);
    Engine parallel(cfg);
    parallel.setThreadCount(6);
    Control control;
    control.throttle = 0.1;
    control.ignition = control.starter = true;
    control.fixedStep = 1e-5;
    for (int i = 0; i < 1000; ++i) {
        serial.step(control);
        parallel.step(control);
    }
    check(serial.state().rpm() == parallel.state().rpm(), "parallel engine RPM reproducibility");
    check(serial.state().engineFlagsValid == parallel.state().engineFlagsValid
          && serial.state().ignitionOn == parallel.state().ignitionOn
          && serial.state().starterActive == parallel.state().starterActive
          && serial.state().fuelEnabled == parallel.state().fuelEnabled
          && serial.state().running == parallel.state().running
          && serial.state().cylinderSpark == parallel.state().cylinderSpark
          && serial.state().cylinderFueling == parallel.state().cylinderFueling
          && serial.state().cylinderBurning == parallel.state().cylinderBurning,
          "parallel engine read-only event flags parity");
    for (std::size_t p = 0; p < serial.pipes().size(); ++p) {
        const auto first = serial.pipes()[p].state();
        const auto second = parallel.pipes()[p].state();
        for (std::size_t c = 0; c < first.size(); ++c) {
            const auto delta = first[c] - second[c];
            check(delta.mass == 0 && delta.momentum == 0 && delta.energy == 0 && delta.fresh == 0,
                  "parallel pipe state reproducibility");
        }
    }
}

void camPhasing(EngineConfig cfg,bool cuda=false) {
    cfg.intakeCamRetard=24;
    cfg.exhaustCamRetard=-8;
    cfg.camRampStartRpm=160;
    cfg.camRampEndRpm=300;
    cfg.camMinPedal=0.5;
    cfg.camResponse=0.035;
    Engine engine(cfg);
    if(cuda) engine.setCuda(true);
    else engine.setThreadCount(3);
    while(engine.state().time<0.28)
        engine.step({1,0,true,true,{}});
    const double intake=engine.state().intakeCamOffset;
    const double exhaust=engine.state().exhaustCamOffset;
    check(intake>14*degrees && intake<=24*degrees && exhaust<-4*degrees && exhaust>=-8*degrees,
          "speed and load actuate independent cam offsets");
    const double stop=engine.state().time+0.12;
    while(engine.state().time<stop)
        engine.step({0,0,true,false,{}});
    check(engine.state().intakeCamOffset>=0 && engine.state().intakeCamOffset<0.05*intake &&
          engine.state().exhaustCamOffset<=0 && std::abs(engine.state().exhaustCamOffset)<0.05*std::abs(exhaust),
          "cam phasers return smoothly toward base timing after pedal release");
}

#ifdef KINETRA_HAS_CUDA
void cudaPipe(int cells,bool thermal=false) {
    const double pressure=thermal?380000:atmosphere;
    Pipe cpu(0.02*cells, cells, 0.003, {1.2,0,pressure,0.7},thermal);
    std::vector<double> areas(static_cast<std::size_t>(cells)+1);
    for (int i=0;i<cells;++i) {
        const double phase=2*pi*i/cells;
        areas[i]=0.003+0.0004*std::cos(phase);
        cpu.set(i,{1.2+0.08*std::sin(phase), 55*std::sin(phase), pressure+5000*std::cos(phase), 0.6+0.2*std::cos(phase)});
    }
    areas.back()=areas.front();
    cpu.setGeometry(areas,0.04,190,510);
    cpu.left.type=cpu.right.type=BoundaryType::periodic;
    CudaNetwork device({&cpu,1});
    constexpr double dt=1e-5;
    constexpr int steps=80;
    const bool batch=cells>128;
    if(batch) device.advanceFixed({&cpu,1},dt,steps);
    for (int step=0;step<steps;++step) {
        const bool linear=step!=40;
        check(cpu.stage(dt,batch||linear,StepLimit::prepareNext),"CPU pipe comparison step");
        if(!batch) {
            check(device.stage({&cpu,1},dt,linear),"CUDA pipe comparison step");
            device.commit();
        }
        cpu.commit();
    }
    const auto committed=device.report(0);
    auto invalid=cpu;
    invalid.left={BoundaryType::prescribed,{},Gas{-1e7,0,0,0}};
    invalid.right.type=BoundaryType::wall;
    check(!device.stage({&invalid,1},dt,true),"short CUDA pipe rejects negative mass");
    check(device.report(0).left.p==committed.left.p,"short CUDA pipe keeps accepted report on rejection");

    check(cpu.stage(dt,true,StepLimit::prepareNext),"short CPU pipe after retry");
    check(device.stage({&cpu,1},dt,true),"short CUDA pipe after retry");
    cpu.commit();
    device.commit();
    auto gpu=cpu;
    device.download({&gpu,1});
    double pressureError=0;
    for(int i=0;i<cells;++i) pressureError=std::max(pressureError,std::abs(cpu.at(i).p-gpu.at(i).p));
    const auto report=device.report(0);
    const auto label=std::string(thermal?"Thermal CUDA ":"CUDA ")+std::to_string(cells)+"-cell pressure delta Pa";
    metric(label.c_str(),pressureError);
    check(pressureError<1e-6,"short CUDA pipe field parity");
    check(std::abs(report.leftFlux.mass-cpu.fluxLeft().mass)<1e-8,"short CUDA pipe boundary flux parity");
    check(std::abs(report.heat-cpu.wallHeat())<1e-10,"short CUDA pipe wall heat parity");
    check(std::abs(report.stableStep/cpu.stableStep()-1)<1e-12,"short CUDA pipe CFL parity");
}
#endif

void balance(const Engine& engine,Gas initial) {
    const auto final=engine.inventory();
    const auto ledger=engine.balance();
    const auto mass=final.mass-initial.mass-ledger.ambient.mass-ledger.fuel;
    const auto energy=final.energy-initial.energy-(ledger.ambient.energy+ledger.fuelSensible+ledger.combustion+
         ledger.cylinderHeat+ledger.ductHeat-ledger.cylinderWork);
    metric("coupled gas mass residual kg",std::abs(mass));
    metric("coupled gas energy residual J",std::abs(energy));
    check(std::abs(mass)<2e-10&&std::abs(energy)<5e-5,"pipe/valve/junction mass or energy balance");
}

double sixHalfOrderRatio(const EngineConfig& cfg, int profile, bool pathResolved = false) {
    EngineState state;
    state.cylinderCount = 6;
    state.omega = 6000.0 * 2.0 * pi / 60.0;
    state.cylinderBank.fill(0);
    const auto layout = geometry(cfg);
    for (int i = 0; i < 6; ++i) state.cylinderBank[static_cast<std::size_t>(i)] = layout[static_cast<std::size_t>(i)].bank;
    state.exhaustRunnerLength = cfg.exhaustRunner;
    state.exhaustTailLength = cfg.tailLength;
    std::unique_ptr<Acoustics> mixerStorage;
    if (pathResolved) {
        AudioOptions options;
        options.propagation = PropagationMode::pathResolved;
        options.mastering = MasteringMode::raw;
        options.flowNoise = FlowNoiseMode::stateDriven;
        options.exhaustIr = ExhaustIrMode::dry;
        options.exhaustStaticGain = 1.0;
        mixerStorage = std::make_unique<Acoustics>(cfg, 48000, 1.65, 0.0, options);
    } else {
        mixerStorage = std::make_unique<Acoustics>(48000, 1.65, 0, cfg.intakeBranches() == 2, profile == 1, profile == 2);
    }
    Acoustics& mixer = *mixerStorage;
    constexpr double dt = 1.0 / 48000.0;
    constexpr int warmup = 2400, measure = 7680;
    state.time = dt;
    const double orders[] = {1.5, 3.0, 4.5, 6.0, 7.5, 9.0};
    std::array<double, 6> re{}, im{};
    int sample = 0;
    for (int step = 0; step < warmup + measure; ++step) {
        for (int i = 0; i < 6; ++i) {
            const double local = wrap(state.angle - layout[static_cast<std::size_t>(i)].phase, cycle);
            state.exhaustRunnerPressure[static_cast<std::size_t>(i)] = 1.0e5 * std::exp(6.0 * (std::cos(0.5 * local) - 1.0));
        }
        const auto frames = mixer.update(state);
        for (int f = 0; f < frames.count; ++f) {
            if (step >= warmup) {
                const double value = 0.5 * (frames.values[f].left + frames.values[f].right);
                const double t = static_cast<double>(sample) / 48000.0;
                for (std::size_t o = 0; o < std::size(orders); ++o) {
                    const double phase = 2.0 * pi * orders[o] * 100.0 * t;
                    re[o] += value * std::cos(phase);
                    im[o] += value * std::sin(phase);
                }
                ++sample;
            }
        }
        state.time += dt;
        state.angle = wrap(state.angle + state.omega * dt, cycle);
    }
    std::array<double, 6> power{};
    for (std::size_t o = 0; o < std::size(orders); ++o) power[o] = re[o] * re[o] + im[o] * im[o];
    const double firing = power[1] + power[3] + power[5];
    const double half = power[0] + power[2] + power[4];
    return half / std::max(firing, 1e-30);
}

void inline6Engine(const std::filesystem::path& file) {
    const auto cfg = loadConfig(file);
    Engine engine(cfg);
    engine.setThreadCount(2);
    Acoustics mixer(48000, 1.65, 0, cfg.intakeBranches() == 2, inlineEvenFireLayout(cfg));
    const auto initial = engine.inventory();
    double peakAudio = 0.0, peakLeft = 0.0, peakRight = 0.0;
    double peakFlow0 = 0.0, peakFlow1 = 0.0;
    auto run = [&](double duration, Control input) {
        const double stop = engine.state().time + duration;
        while (engine.state().time < stop - 1e-12) {
            engine.step(input, std::min(stop - engine.state().time, 1.0 / 30000.0));
            const auto& state = engine.state();
            peakFlow0 = std::max(peakFlow0, std::abs(state.exhaustFlow[0]));
            peakFlow1 = std::max(peakFlow1, std::abs(state.exhaustFlow[1]));
            const auto audio = mixer.update(state);
            for (int i = 0; i < audio.count; ++i) {
                const auto frame = audio.values[i];
                check(std::isfinite(frame.left) && std::isfinite(frame.right), "inline-six audio remains finite");
                peakLeft = std::max(peakLeft, std::abs(double(frame.left)));
                peakRight = std::max(peakRight, std::abs(double(frame.right)));
                peakAudio = std::max({peakAudio, std::abs(double(frame.left)), std::abs(double(frame.right))});
            }
        }
    };
    run(0.35, {0.35, 0, true, true, {}});
    run(0.35, {0.55, 0, true, false, {}});
    engine.refreshFields();
    balance(engine, initial);
    metric("inline-six short-run RPM", engine.state().rpm());
    metric("inline-six twin exhaust peak flow m3/s", std::min(peakFlow0, peakFlow1));
    metric("inline-six offline audio peak", peakAudio);
    check(engine.state().rpm() > cfg.starterRpm && engine.balance().combustion > 0.0,
          "inline-six fires and runs on both exhaust groups");
    check(peakFlow0 > 1e-5 && peakFlow1 > 1e-5, "inline-six uses both logical exhaust collectors");
    check(peakAudio > 0.005 && peakAudio < 0.98 && peakLeft > 0.0 && peakRight > 0.0,
          "inline-six stereo audio is present and bounded");
    check(engine.profile().firstOrder * 200 < engine.profile().steps && engine.profile().retries == 0,
          "inline-six short run has no numerical fallback");
    const double defaultHalf = sixHalfOrderRatio(cfg, 0);
    const double inlineHalf = sixHalfOrderRatio(cfg, 1);
    const double pathHalf = sixHalfOrderRatio(cfg, 1, true);
    metric("inline-six half-order ratio V8-profile", defaultHalf);
    metric("inline-six half-order ratio inline-profile", inlineHalf);
    metric("inline-six half-order ratio path-resolved", pathHalf);
    check(inlineHalf < 0.05 && inlineHalf < 0.25 * defaultHalf,
          "inline-six acoustic groups merge into the 3rd-order firing tone");
    check(pathHalf < 0.05, "inline-six path-resolved candidate preserves merged firing tone");
}

void boxer6Engine(const std::filesystem::path& file) {
    const auto cfg = loadConfig(file);
    Engine engine(cfg);
    engine.setThreadCount(2);
    Acoustics mixer(48000, 1.65, 0, cfg.intakeBranches() == 2, false, boxerSixLayout(cfg));
    const auto initial = engine.inventory();
    double peakAudio = 0.0, peakLeft = 0.0, peakRight = 0.0;
    double peakFlow0 = 0.0, peakFlow1 = 0.0;
    auto run = [&](double duration, Control input) {
        const double stop = engine.state().time + duration;
        while (engine.state().time < stop - 1e-12) {
            engine.step(input, std::min(stop - engine.state().time, 1.0 / 30000.0));
            const auto& state = engine.state();
            peakFlow0 = std::max(peakFlow0, std::abs(state.exhaustFlow[0]));
            peakFlow1 = std::max(peakFlow1, std::abs(state.exhaustFlow[1]));
            const auto audio = mixer.update(state);
            for (int i = 0; i < audio.count; ++i) {
                const auto frame = audio.values[i];
                check(std::isfinite(frame.left) && std::isfinite(frame.right), "boxer-six audio remains finite");
                peakLeft = std::max(peakLeft, std::abs(double(frame.left)));
                peakRight = std::max(peakRight, std::abs(double(frame.right)));
                peakAudio = std::max({peakAudio, std::abs(double(frame.left)), std::abs(double(frame.right))});
            }
        }
    };
    run(0.35, {0.35, 0, true, true, {}});
    run(0.35, {0.55, 0, true, false, {}});
    engine.refreshFields();
    balance(engine, initial);
    metric("boxer-six short-run RPM", engine.state().rpm());
    metric("boxer-six twin exhaust peak flow m3/s", std::min(peakFlow0, peakFlow1));
    metric("boxer-six offline audio peak", peakAudio);
    check(engine.state().rpm() > cfg.starterRpm && engine.balance().combustion > 0.0,
          "boxer-six fires and runs on both exhaust groups");
    check(peakFlow0 > 1e-5 && peakFlow1 > 1e-5, "boxer-six uses both logical exhaust collectors");
    check(peakAudio > 0.005 && peakAudio < 0.98 && peakLeft > 0.0 && peakRight > 0.0,
          "boxer-six stereo audio is present and bounded");
    check(engine.profile().firstOrder * 200 < engine.profile().steps && engine.profile().retries == 0,
          "boxer-six short run has no numerical fallback");
    const double defaultHalf = sixHalfOrderRatio(cfg, 0);
    const double boxerHalf = sixHalfOrderRatio(cfg, 2);
    const double pathHalf = sixHalfOrderRatio(cfg, 2, true);
    metric("boxer-six half-order ratio V8-profile", defaultHalf);
    metric("boxer-six half-order ratio boxer-profile", boxerHalf);
    metric("boxer-six half-order ratio path-resolved", pathHalf);
    check(boxerHalf < 0.05 && boxerHalf < 0.25 * defaultHalf,
          "boxer-six acoustic groups merge into the 3rd-order firing tone");
    check(pathHalf < 0.05, "boxer-six path-resolved candidate preserves merged firing tone");
}

void thermalEngine(EngineConfig cfg,bool cuda) {
    cfg.gasModel=1;
    cfg.crossover=2;
    Engine engine(cfg);
    if(cuda) engine.setCuda(true);
    else engine.setThreadCount(3);
    const auto initial=engine.inventory();
    double peak=0;
    while(engine.state().time<0.32) {
        engine.step({0.33,0,true,true,{}});
        peak=std::max(peak,engine.cylinders()[0].state().p);
    }
    engine.refreshFields();
    balance(engine,initial);
    metric(cuda?"CUDA thermal engine RPM":"CPU thermal engine RPM",engine.state().rpm());
    check(peak>2e6 && engine.balance().combustion>0 && engine.state().rpm()>cfg.starterRpm,
          "thermal coupled engine fires and makes starter-independent torque");
    check(engine.profile().firstOrder*200<engine.profile().steps && engine.profile().retries==0,
          "thermal coupled runner reconstruction at nearly pure gas states");
}

void dualIntake(EngineConfig cfg, bool split, bool cuda) {
    cfg.intakeLayout = split ? 2 : 1;
    cfg.intakeFlapLoss = 4;
    cfg.intakeFlapResponse = 0.015;
    cfg.throttleDiameter = 0.068;
    Engine engine(cfg);
    if (cuda) engine.setCuda(true);
    else engine.setThreadCount(3);
    const auto initial = engine.inventory();
    int mouths = 0;
    for (const auto& loc : engine.locations())
        if (loc.role==PipeRole::airbox) ++mouths;
    check(mouths==2,"two separate intake ducts");
    double difference = 0, inflow[2]{};
    while (engine.state().time<0.14) {
        const auto previous = engine.state().plenumPressure;
        const double dt = engine.step({0.04,0,true,true,{}});
        const auto& state = engine.state();
        difference = std::max(difference,std::abs(state.plenumPressure[0]-state.plenumPressure[1]));
        for (int i=0; i<2; ++i) inflow[i]-=dt*state.inletFlow[i];
        check(state.intakeFlow==state.inletFlow[0]+state.inletFlow[1],"summed intake volume velocity");
        if (previous[0]>0) {
            for (std::size_t p=0; p<engine.pipes().size(); ++p) {
                const auto& location=engine.locations()[p];
                if (location.role!=PipeRole::intake) continue;
                const auto bank=engine.layout()[location.number].bank;
                check(engine.pipes()[p].left.reservoir.p==previous[split?bank:0],"runner uses its committed plenum");
            }
        }
    }
    check(split?difference>50:difference==0,"split pressure pulses and shared plenum pressure");
    check(engine.state().intakeFlapClosure>0.97,"charge-motion flap closes at low load");
    while (engine.state().time<0.23) {
        const double dt = engine.step({1,0,true,true,{}});
        for (int i=0; i<2; ++i) inflow[i]-=dt*engine.state().inletFlow[i];
    }
    check(inflow[0]>0 && inflow[1]>0,"both intake mouths draw net air through startup and throttle opening");
    check(engine.state().intakeFlapClosure<0.01,"charge-motion flap opens at high pedal");
    engine.refreshFields();
    balance(engine,initial);
    metric(split?"split intake peak bank pressure delta Pa":"shared intake peak bank pressure delta Pa",difference);
}

void stereoIntake() {
    auto left=std::make_unique<Acoustics>(48000,1.65,0,true);
    auto right=std::make_unique<Acoustics>(48000,1.65,0,true);
    const AudioMix intakeOnly{false,true,false,false};
    EngineState a,b;
    double peak=0,stereo=0;
    for (int i=1; i<=1800; ++i) {
        a.time=b.time=i/60000.0;
        a.inletFlow[0]=b.inletFlow[1]=0.005*std::sin(2*pi*470*a.time);
        const auto l=left->update(a,intakeOnly), r=right->update(b,intakeOnly);
        check(l.count==r.count,"dual inlet sample clock");
        for (int j=0; j<l.count; ++j) {
            const auto x=l.values[j], y=r.values[j];
            check(std::abs(x.left-y.right)<1e-7 && std::abs(x.right-y.left)<1e-7,"intake stereo mirror");
            peak=std::max(peak,double(std::abs(x.left)));
            stereo=std::max(stereo,double(std::abs(x.left-x.right)));
        }
    }
    check(peak>0.001 && stereo>0.0001,"audible independent intake radiation and path delay");
}

void audioChain() {
    {
        constexpr int block = 32, impulseLength = 300, inputLength = 600;
        std::vector<float> impulse(impulseLength), input(inputLength);
        for (int i = 0; i < impulseLength; ++i)
            impulse[i] = static_cast<float>(std::sin(0.31 * i) * std::exp(-i / 95.0)
                                           + 0.4 * std::cos(0.83 * i) * std::exp(-i / 40.0));
        for (int i = 0; i < inputLength; ++i)
            input[i] = static_cast<float>(std::sin(0.07 * i) + 0.5 * std::cos(0.23 * i));
        PartitionedConvolver convolver;
        convolver.configure(impulse, block);
        double error = 0, reference = 1e-12;
        for (int n = 0; n < inputLength; ++n) {
            const float got = convolver.process(input[n]);
            double expected = 0;
            for (int j = 0; j <= n && j < impulseLength; ++j)
                expected += static_cast<double>(impulse[j]) * input[n - j];
            error = std::max(error, std::abs(got - expected));
            reference = std::max(reference, std::abs(expected));
        }
        metric("partitioned convolver maximum relative error", error / reference);
        check(error / reference < 2e-4, "partitioned convolution matches direct convolution");
    }
    auto run = [](Acoustics& acoustics) {
        std::vector<AudioFrame> frames;
        EngineState state;
        state.cylinderCount = 8;
        state.exhaustRunnerLength = 0.34;
        state.exhaustTailLength = 1.24;
        for (int i = 0; i < 8; ++i) state.cylinderBank[i] = i < 4 ? 0 : 1;
        const AudioMix exhaustOnly{true, false, false, false};
        constexpr double rate = 60000, omega = 4000 * 2 * pi / 60;
        for (int step = 1; step <= 2400; ++step) {
            state.time = step / rate;
            state.omega = omega;
            state.angle = std::fmod(step * omega / rate, cycle);
            for (int i = 0; i < 8; ++i) {
                double local = std::fmod(state.angle - i * pi / 2 + cycle, cycle);
                const double pulse = local < 0.8 ? std::sin(pi * local / 0.8) : 0.0;
                state.exhaustRunnerPressure[i] = 8000 * pulse - 1500;
                state.exhaustRunnerDynamic[i] = 200 * pulse;
            }
            state.exhaustFlow[0] = 0.02 * std::sin(4 * state.angle) + 0.01 * std::sin(state.angle);
            state.exhaustFlow[1] = 0.02 * std::sin(4 * state.angle + 0.7) + 0.01 * std::sin(state.angle + 0.7);
            state.mechanicalForce = 400 * std::sin(3 * state.angle);
            state.valveSeatVelocity = step % 120 == 0 ? 0.02 : 0;
            const auto result = acoustics.update(state, exhaustOnly);
            for (int i = 0; i < result.count; ++i) frames.push_back(result.values[i]);
        }
        return frames;
    };
    auto a = std::make_unique<Acoustics>(48000, 1.65, 0, false);
    auto b = std::make_unique<Acoustics>(48000, 1.65, 0, false);
    const auto base = run(*a);
    const auto repeat = run(*b);
    check(!base.empty() && base.size() == repeat.size(), "audio frame count");
    for (std::size_t i = 0; i < base.size(); ++i)
        check(base[i].left == repeat[i].left && base[i].right == repeat[i].right,
              "audio procedural determinism");
    const auto temporary = std::filesystem::current_path();
    const auto impulsePath = temporary / "kinetra-test-impulse.wav";
    const auto resampledPath = temporary / "kinetra-test-impulse-44k.wav";
    const auto silentPath = temporary / "kinetra-test-silent.wav";
    const auto invalidPath = temporary / "kinetra-test-invalid.wav";
    try {
        {
            WavWriter writer(impulsePath, 48000);
            writer.append({0.7f, -0.5f});
            writer.append({-0.2f, 0.4f});
            for (int i = 1; i < 120; ++i) {
                const float value = static_cast<float>(0.3 * std::exp(-i / 30.0) * std::sin(0.2 * i));
                writer.append({value, -value});
            }
            writer.finish();
        }
        {
            WavWriter writer(resampledPath, 44100);
            writer.append({0.6f, 0.6f});
            for (int i = 1; i < 80; ++i) {
                const float value = static_cast<float>(0.2 * std::exp(-i / 25.0) * std::cos(0.4 * i));
                writer.append({value, value});
            }
            writer.finish();
        }
        {
            WavWriter writer(silentPath, 48000);
            for (int i = 0; i < 32; ++i) writer.append({0.f, 0.f});
            writer.finish();
        }
        {
            std::ofstream invalid(invalidPath, std::ios::binary);
            invalid << "not a wave file";
        }
        auto loaded = std::make_unique<Acoustics>(48000, 1.65, 0, false);
        loaded->loadImpulseResponse(impulsePath);
        const auto transformed = run(*loaded);
        check(transformed.size() == base.size(), "loaded impulse frame count");
        bool differs = false, finite = true;
        double peak = 0;
        for (std::size_t i = 0; i < transformed.size(); ++i) {
            differs |= transformed[i].left != base[i].left || transformed[i].right != base[i].right;
            finite &= std::isfinite(transformed[i].left) && std::isfinite(transformed[i].right);
            peak = std::max({peak, double(std::abs(transformed[i].left)), double(std::abs(transformed[i].right))});
        }
        check(differs && finite && peak > 0.01 && peak < 1.0, "loaded impulse response output");
        auto restored = std::make_unique<Acoustics>(48000, 1.65, 0, false);
        restored->loadImpulseResponse(resampledPath);
        restored->useProceduralImpulseResponse();
        const auto restoredFrames = run(*restored);
        check(restoredFrames.size() == base.size(), "restored impulse frame count");
        for (std::size_t i = 0; i < base.size(); ++i)
            check(restoredFrames[i].left == base[i].left && restoredFrames[i].right == base[i].right,
                  "procedural impulse response restoration");
        bool silentRejected = false, invalidRejected = false;
        try { loaded->loadImpulseResponse(silentPath); } catch (const std::runtime_error&) { silentRejected = true; }
        try { loaded->loadImpulseResponse(invalidPath); } catch (const std::runtime_error&) { invalidRejected = true; }
        check(silentRejected && invalidRejected, "impulse response rejection");
    } catch (...) {
        std::filesystem::remove(impulsePath);
        std::filesystem::remove(resampledPath);
        std::filesystem::remove(silentPath);
        std::filesystem::remove(invalidPath);
        throw;
    }
    std::filesystem::remove(impulsePath);
    std::filesystem::remove(resampledPath);
    std::filesystem::remove(silentPath);
    std::filesystem::remove(invalidPath);
    auto highRate = std::make_unique<Acoustics>(96000, 1.65, 0, false);
    const auto highFrames = run(*highRate);
    check(!highFrames.empty() && std::abs(static_cast<long long>(highFrames.size())
                                         - 2 * static_cast<long long>(base.size())) <= 2,
          "96 kHz audio frame count");
    for (const auto& frame : highFrames)
        check(std::isfinite(frame.left) && std::isfinite(frame.right)
              && std::abs(frame.left) < 1.0f && std::abs(frame.right) < 1.0f,
              "96 kHz audio output");
    auto tailpipe = std::make_unique<Acoustics>(48000, 1.65, 0, false);
    tailpipe->setExhaustSource(ExhaustSource::tailpipe);
    check(tailpipe->exhaustSource() == ExhaustSource::tailpipe, "exhaust source selection");
    const auto tailFrames = run(*tailpipe);
    check(tailFrames.size() == base.size(), "tailpipe frame count");
    bool tailDiffers = false;
    double tailPeak = 0;
    for (std::size_t i = 0; i < tailFrames.size(); ++i) {
        tailDiffers |= tailFrames[i].left != base[i].left || tailFrames[i].right != base[i].right;
        tailPeak = std::max({tailPeak, double(std::abs(tailFrames[i].left)),
                             double(std::abs(tailFrames[i].right))});
    }
    metric("tailpipe source peak", tailPeak);
    check(tailDiffers && tailPeak > 0.01, "tailpipe exhaust source output");
}

void driveline(const EngineConfig& baseConfig) {
    DrivelineConfig config;
    config.gearRatios = {3.0, 2.0, 1.5, 1.0, 0.8, 0.65};
    config.reverseRatio = -3.2;
    config.finalDrive = 4.0;
    config.efficiency = 1.0;
    config.maxClutchTorque = 600.0;
    config.gearboxInertia = 0.02;
    config.maxBrakeTorque = 10000.0;
    Driveline unit(config);
    check(std::abs(config.totalRatio(0)) < 1e-15 && std::abs(config.totalRatio(-1) + 12.8) < 1e-12
          && std::abs(config.totalRatio(1) - 12.0) < 1e-12, "driveline ratio mapping");
    bool invalidRatio = false, invalidEfficiency = false, invalidGear = false;
    try {
        DrivelineConfig bad = config;
        bad.gearRatios[2] = 0;
        bad.validate();
    } catch (const std::invalid_argument&) { invalidRatio = true; }
    try {
        DrivelineConfig bad = config;
        bad.efficiency = 1.2;
        bad.validate();
    } catch (const std::invalid_argument&) { invalidEfficiency = true; }
    try {
        Driveline bad(config);
        (void)bad.couple(0, 0, 0.37, 0, 2.4, 0, {1.0, 99, 0.0}, 1e-5);
    } catch (const std::invalid_argument&) { invalidGear = true; }
    check(invalidRatio && invalidEfficiency && invalidGear, "driveline validation");

    {
        // AWD centre-differential split, per-wheel torque conservation and LSD transfer.
        constexpr double Ie = 0.37, dt = 1e-5;
        DrivelineConfig awdConfig = config;
        awdConfig.layout = DriveLayout::allWheelDrive;
        awdConfig.frontTorqueShare = 0.40;
        awdConfig.rearLsdStiffness = 1000.0;
        awdConfig.rearLsdTorqueCapacity = 200.0;
        awdConfig.centreLsdStiffness = 0.0;
        Driveline awd(awdConfig);
        awdConfig.validate();
        const std::array<double, 4> omega{10.0, 10.0, 10.0, 10.0};
        const std::array<double, 4> inertia{2.0, 2.0, 2.0, 2.0};
        const std::array<double, 4> load{0.0, 0.0, 0.0, 0.0};
        const double ratio = awdConfig.totalRatio(1);
        const auto split = awd.coupleWheels(ratio * 10.0, 200.0, Ie, omega, inertia, load, {1.0, 1, 0.0}, dt);
        double total = 0.0;
        for (double torque : split.wheelTorque) total += torque;
        metric("AWD torque split front share", (split.wheelTorque[0] + split.wheelTorque[1]) / total);
        check(split.aggregate.locked && total > 1.0
              && std::abs(total - split.aggregate.wheelTorque) < 1e-9
              && std::abs((split.wheelTorque[0] + split.wheelTorque[1]) / total - 0.40) < 1e-9
              && std::abs(split.wheelTorque[0] - split.wheelTorque[1]) < 1e-9
              && std::abs(split.wheelTorque[2] - split.wheelTorque[3]) < 1e-9,
              "AWD per-wheel torque split");
        const std::array<double, 4> spunOmega{10.0, 10.0, 13.0, 8.0};
        const auto lsd = awd.coupleWheels(ratio * 10.0, 200.0, Ie, spunOmega, inertia, load, {1.0, 1, 0.0}, dt);
        metric("AWD rear LSD transfer N m", lsd.rearLsdTransfer);
        check(lsd.rearLsdTransfer > 0 && lsd.wheelTorque[2] < lsd.wheelTorque[3]
              && std::abs(lsd.wheelTorque[2] - lsd.wheelTorque[3]
                          + 2.0 * lsd.rearLsdTransfer) < 1e-9,
              "AWD limited-slip rear torque transfer");
        const auto capped = [&]() {
            const std::array<double, 4> extreme{10.0, 10.0, 100.0, -100.0};
            return awd.coupleWheels(ratio * 10.0, 200.0, Ie, extreme, inertia, load, {1.0, 1, 0.0}, dt);
        }();
        check(std::abs(capped.rearLsdTransfer) <= awdConfig.rearLsdTorqueCapacity + 1e-12,
              "AWD limited-slip torque cap");
        DrivelineConfig rwdConfig = config;
        rwdConfig.layout = DriveLayout::rearWheelDrive;
        rwdConfig.rearLsdStiffness = 0.0;
        const auto rwd = Driveline(rwdConfig).coupleWheels(
            ratio * 10.0, 200.0, Ie, omega, inertia, load, {1.0, 1, 0.0}, dt);
        check(rwd.wheelTorque[0] == 0 && rwd.wheelTorque[1] == 0
              && std::abs(rwd.wheelTorque[2] - rwd.wheelTorque[3]) < 1e-9,
              "RWD layout isolates front axle");
        check(std::abs(split.reflectedInertia[0] + split.reflectedInertia[1]
                       + split.reflectedInertia[2] + split.reflectedInertia[3]
                       - split.aggregate.reflectedInertia) < 1e-12,
              "AWD reflected inertia distribution");
    }

    const double Ie = 0.37, Iw = 2.4, dt = 1e-5;
    const double ratio = config.totalRatio(1);
    {
        const double omegae = ratio * 10.0;
        const double omegaw = 10.0;
        const double torque = 200.0;
        const auto output = unit.couple(omegae, torque, Ie, omegaw, Iw, 0.0, {1.0, 1, 0.0}, dt);
        const double reflected = config.gearboxInertia * ratio * ratio;
        const double outputInertia = Iw + reflected;
        const double expectedAcceleration = torque / (Ie + outputInertia / (ratio * ratio));
        const double engineAcceleration = (torque + output.crankTorque) / Ie;
        const double wheelAcceleration = output.wheelTorque / outputInertia;
        metric("locked driveline engine acceleration error",
               std::abs(engineAcceleration - expectedAcceleration));
        check(output.locked && !output.slipping, "locked clutch detection");
        check(std::abs(engineAcceleration - expectedAcceleration) < 1e-9
              && std::abs(engineAcceleration - ratio * wheelAcceleration) < 1e-9,
              "locked clutch shared acceleration");
        check(std::abs(output.slip) < 1e-12 && output.slipPower == 0 && output.gearLossPower == 0,
              "locked clutch loss-free state");
    }
    {
        DrivelineConfig slippingConfig = config;
        slippingConfig.efficiency = 0.90;
        Driveline slippingUnit(slippingConfig);
        double omegae = 1000.0 * 2 * pi / 60.0;
        double omegaw = 0.0;
        const double torque = 150.0;
        double work = 0.0, slipEnergy = 0.0, gearEnergy = 0.0;
        bool sawSlip = false;
        for (int step = 0; step < 30000; ++step) {
            const auto output = slippingUnit.couple(omegae, torque, Ie, omegaw, Iw, 0.0,
                                                    {0.5, 1, 0.0}, dt);
            const double outputInertia = Iw + output.reflectedInertia;
            const double nextE = omegae + (torque + output.crankTorque) / Ie * dt;
            const double nextW = omegaw + output.wheelTorque / outputInertia * dt;
            work += torque * 0.5 * (omegae + nextE) * dt;
            slipEnergy += output.slipPower * dt;
            gearEnergy += output.gearLossPower * dt;
            sawSlip |= output.slipping;
            omegae = nextE;
            omegaw = nextW;
        }
        const double reflected = config.gearboxInertia * ratio * ratio;
        const double initialKe = 0.5 * Ie * std::pow(1000.0 * 2 * pi / 60.0, 2);
        const double finalKe = 0.5 * Ie * omegae * omegae + 0.5 * (Iw + reflected) * omegaw * omegaw;
        const double residual = work - (finalKe - initialKe) - slipEnergy - gearEnergy;
        metric("clutch slip launch speed rad/s", omegae);
        metric("clutch slip launch work residual fraction", std::abs(residual) / std::max(1.0, std::abs(work)));
        check(sawSlip && omegaw > 1.0, "slipping clutch launch");
        check(std::abs(omegae - ratio * omegaw) < 1e-6, "clutch lock after launch");
        check(std::abs(residual) / std::max(1.0, std::abs(work)) < 2e-4, "clutch launch energy ledger");
    }
    {
        const auto neutral = unit.couple(100.0, 200.0, Ie, 0.0, Iw, 0.0, {1.0, 0, 0.5}, dt);
        check(neutral.ratio == 0 && neutral.crankTorque == 0 && neutral.wheelTorque == 0
              && neutral.reflectedInertia == 0 && std::abs(neutral.wheelBrakeTorque - 5000.0) < 1e-9,
              "neutral gear and brake output");
        const double reverse = config.totalRatio(-1);
        const auto reverseOutput = unit.couple(reverse * 10.0, 100.0, Ie, 10.0, Iw, 0.0,
                                               {1.0, -1, 0.0}, dt);
        check(reverseOutput.ratio < 0 && reverseOutput.wheelTorque < 0 && reverseOutput.locked,
              "reverse gear direction");
        const auto disengaged = unit.couple(100.0, 200.0, Ie, 0.0, Iw, 0.0, {0.0, 1, 0.0}, dt);
        check(disengaged.clutchTorque == 0 && disengaged.crankTorque == 0
              && disengaged.wheelTorque == 0 && !disengaged.slipping, "disengaged clutch");
    }
    {
        EngineConfig cfg = baseConfig;
        cfg.baseFriction = 0;
        cfg.viscousFriction = 0;
        Engine unloaded(cfg), loaded(cfg);
        Control plain;
        plain.ignition = false;
        plain.starter = false;
        Control torque = plain;
        torque.drivelineTorque = 50.0;
        while (unloaded.state().time < 0.02)
            unloaded.step(plain, 1.0 / 30000.0);
        while (loaded.state().time < 0.02)
            loaded.step(torque, 1.0 / 30000.0);
        metric("engine load port speed increase rad/s",
               loaded.state().omega - unloaded.state().omega);
        check(loaded.state().drivelineTorque == 50.0 && loaded.state().omega > unloaded.state().omega,
              "engine crank load port");
    }
}

void vehicle() {
    TireConfig tire;
    tire.validate();
    bool invalidTire = false;
    try { TireConfig bad = tire; bad.peakFriction = 0; bad.validate(); }
    catch (const std::invalid_argument&) { invalidTire = true; }
    check(invalidTire, "tire configuration validation");
    const auto zero = tireForces(tire, 4000, 0.0, 0.0);
    check(zero.magnitude == 0 && zero.longitudinal == 0 && zero.lateral == 0, "zero-slip tire force");
    const auto longitudinal = tireForces(tire, 4000, 0.05, 0.0);
    const auto lateral = tireForces(tire, 4000, 0.0, 0.05);
    check(longitudinal.longitudinal > 0 && std::abs(longitudinal.lateral) < 1e-9, "longitudinal tire force sign");
    check(lateral.lateral < 0 && std::abs(lateral.longitudinal) < 1e-9, "lateral tire force sign");
    const auto peak = tireForces(tire, 4000, tire.peakSlipRatio, 0.0);
    metric("tire peak force fraction", peak.magnitude / (tire.peakFriction * 4000));
    check(peak.magnitude > 0.98 * tire.peakFriction * 4000
          && peak.magnitude < 1.02 * tire.peakFriction * 4000, "tire peak friction");
    const auto combined = tireForces(tire, 4000, 0.20, 0.20);
    check(combined.magnitude <= tire.peakFriction * 4000 * 1.01, "combined-slip friction limit");
    const auto heavier = tireForces(tire, 8000, tire.peakSlipRatio, 0.0);
    check(heavier.magnitude / 8000 < peak.magnitude / 4000, "tire load sensitivity");
    check(tireRollingResistance(tire, 4000, 10.0) < 0, "tire rolling resistance");
    const auto cambered = tireForces(tire, 4000, 0.0, 0.0, 1.0, 0.05);
    check(cambered.magnitude > 0 && cambered.lateral < -1.0
          && cambered.magnitude <= tire.peakFriction * 4000 * 1.01, "tire camber thrust");
    bool invalidCamber = false;
    try { TireConfig bad = tire; bad.camberStiffness = -1; bad.validate(); }
    catch (const std::invalid_argument&) { invalidCamber = true; }
    check(invalidCamber, "tire camber configuration validation");

    VehicleConfig config;
    config.downforceArea = 0;
    config.dragArea = 0;
    config.tire.rollingResistance = 0;
    config.validate();
    metric("front static weight share", config.frontShare());
    const double frontCornerMass = 0.5 * config.sprungMass() * config.frontShare();
    const double rearCornerMass = 0.5 * config.sprungMass() * (1.0 - config.frontShare());
    const double frontRideHz = std::sqrt(config.suspensionStiffnessFront / frontCornerMass) / (2.0 * pi);
    const double rearRideHz = std::sqrt(config.suspensionStiffnessRear / rearCornerMass) / (2.0 * pi);
    metric("front ride frequency Hz", frontRideHz);
    metric("rear ride frequency Hz", rearRideHz);
    check(config.frontShare() > 0.38 && config.frontShare() < 0.48
          && frontRideHz > 1.4 && frontRideHz < 3.2 && rearRideHz > 1.4 && rearRideHz < 3.2,
          "mid-engine weight distribution and ride frequencies are plausible");
    bool invalidVehicle = false, invalidStep = false;
    try { VehicleConfig bad = config; bad.mass = -1; bad.validate(); }
    catch (const std::invalid_argument&) { invalidVehicle = true; }
    Vehicle vehicle(config);
    try { vehicle.step(-1, {}, 0); }
    catch (const std::invalid_argument&) { invalidStep = true; }
    check(invalidVehicle && invalidStep, "vehicle configuration and timestep validation");

    VehicleState moving;
    moving.vx = 20.0;
    for (int i = 0; i < 4; ++i) moving.wheelOmega[static_cast<std::size_t>(i)] = moving.vx / config.tire.radius;
    const double dt = 1e-3;
    double leftYawRate{}, leftLateral{};
    {
        // 14-DOF static equilibrium: suspension supports sprung weight and tire
        // normal loads sum to total vehicle weight at the design ride height.
        Vehicle resting(config);
        const auto& state = resting.state();
        double loadSum = 0.0, suspensionSum = 0.0;
        for (int i = 0; i < 4; ++i) {
            loadSum += state.normalLoad[static_cast<std::size_t>(i)];
            suspensionSum += state.suspensionForce[static_cast<std::size_t>(i)];
            check(std::abs(state.suspensionCompression[static_cast<std::size_t>(i)]) < 1e-12,
                  "static suspension compression");
        }
        metric("static tire load sum / weight", loadSum / (config.mass * 9.81));
        metric("static suspension force sum / sprung weight", suspensionSum / (config.sprungMass() * 9.81));
        check(std::abs(loadSum / (config.mass * 9.81) - 1.0) < 1e-9
              && std::abs(suspensionSum / (config.sprungMass() * 9.81) - 1.0) < 1e-9
              && std::abs(state.z - config.cgHeight) < 1e-12,
              "3D vehicle static equilibrium");
        for (int step = 0; step < 200; ++step) resting.step(dt, {}, 0.0);
        check(std::hypot(resting.state().z - config.cgHeight, resting.state().suspensionCompression[frontLeft]) < 1e-9
              && resting.state().speed() < 1e-9, "3D vehicle remains at rest");
    }
    {
        // Heave/settle response of the sprung chassis with suspension damping.
        VehicleState dropped;
        dropped.z = config.cgHeight + 0.04;
        Vehicle heave(config, dropped);
        for (int step = 0; step < 3000; ++step) heave.step(dt, {}, 0.0);
        const auto& state = heave.state();
        metric("3D heave residual height error m", std::abs(state.z - config.cgHeight));
        check(std::abs(state.z - config.cgHeight) < 0.002 && std::abs(state.vz) < 0.01
              && std::isfinite(state.roll) && std::isfinite(state.pitch), "3D heave damping to equilibrium");
    }
    {
        // Elevated local surface plane: the vehicle rests above ground z=0.
        VehicleState elevated;
        elevated.z = 1.0 + config.cgHeight;
        Vehicle onPlane(config, elevated);
        VehicleInput plane;
        plane.surfaceHeight = 1.0;
        for (int step = 0; step < 500; ++step) onPlane.step(dt, plane, 0.0);
        metric("3D elevated surface height m", onPlane.state().z);
        check(std::abs(onPlane.state().z - (1.0 + config.cgHeight)) < 0.01,
              "3D elevated surface contact");
    }
    {
        Vehicle straight(config);
        for (int step = 0; step < 2000; ++step)
            straight.step(dt, {0, 0, 0}, 2000.0);
        const auto& state = straight.state();
        metric("straight acceleration speed m/s", state.speed());
        metric("straight acceleration lateral error m/s", std::abs(state.vy));
        metric("straight acceleration pitch rad", state.pitch);
        metric("straight acceleration camber FL rad", state.camber[frontLeft]);
        check(state.vx > 2.0 && std::abs(state.vy) < 1e-6 && std::abs(state.yawRate) < 1e-6
              && std::abs(state.wheelOmega[rearLeft] - state.wheelOmega[rearRight]) < 1e-9
              && std::abs(state.roll) < 1e-9 && state.z > 0.3
              && std::abs(state.camber[frontLeft]) > 1e-4
              && std::abs(state.camber[frontLeft] + state.camber[frontRight]) < 1e-3,
              "straight-line acceleration, symmetry and kinematic camber");
        const auto axle = straight.drivenAxleLoad();
        const auto loads = straight.wheelLoads();
        check(axle.inertia > 0 && axle.omega > 1 && axle.externalTorque < 0
              && loads[frontLeft].inertia == config.wheelInertia
              && loads[rearLeft].externalTorque < 0,
              "driven axle and per-wheel load reporting");
    }
    {
        Vehicle braking(config, moving);
        for (int step = 0; step < 5000; ++step)
            braking.step(dt, {0, 1, 0}, 0.0);
        const auto& state = braking.state();
        metric("braking final speed m/s", state.speed());
        metric("braking peak pitch rad", state.pitch);
        metric("braking distance from 20 m/s m", state.x);
        check(state.speed() < 1.0 && state.vx >= -0.1 && state.x > 3.0 && state.x < 30.0
              && std::isfinite(state.vy) && std::abs(state.brakeTorque[frontLeft]) > 1.0
              && std::isfinite(state.pitch),
              "vehicle braking to rest within friction-bound distance");
    }
    {
        Vehicle cornering(config, moving);
        for (int step = 0; step < 500; ++step)
            cornering.step(dt, {0.15, 0, 0}, 300.0);
        const auto& state = cornering.state();
        leftYawRate = state.yawRate;
        leftLateral = state.ay;
        metric("cornering yaw rate rad/s", state.yawRate);
        metric("cornering lateral acceleration m/s2", state.ay);
        metric("cornering lateral g", state.ay / 9.81);
        metric("cornering roll angle rad", state.roll);
        check(state.yawRate > 0 && state.ay > 0 && std::isfinite(state.vx) && std::isfinite(state.vy)
              && std::abs(state.roll) > 1e-4
              && state.ay > 0.85 * config.tire.peakFriction * 9.81
              && state.ay < 1.05 * config.tire.peakFriction * 9.81,
              "left steer produces left yaw, lateral acceleration near the friction limit and body roll");
    }
    {
        Vehicle right(config, moving);
        for (int step = 0; step < 500; ++step)
            right.step(dt, {-0.15, 0, 0}, 300.0);
        const auto& state = right.state();
        metric("right cornering yaw rate rad/s", state.yawRate);
        metric("right cornering lateral acceleration m/s2", state.ay);
        metric("cornering left/right symmetry error", std::abs(leftYawRate + state.yawRate) + std::abs(leftLateral + state.ay));
        check(state.yawRate < 0 && state.ay < 0 && std::abs(state.roll) > 1e-4
              && std::abs(leftYawRate + state.yawRate) < 1e-9
              && std::abs(leftLateral + state.ay) < 1e-9
              && std::isfinite(state.vx) && std::isfinite(state.vy),
              "right steer produces symmetric right yaw, lateral acceleration and body roll");
    }
    {
        // Ackermann front axle: for a left turn the inner (left) wheel turns
        // more than the outer wheel and cot(outer)-cot(inner) = track/wheelbase.
        Vehicle ackLeft(config, moving);
        ackLeft.step(dt, {0.5, 0.0, 0.0}, 0.0);
        const double leftInner = ackLeft.state().wheelSteerAngle[frontLeft];
        const double leftOuter = ackLeft.state().wheelSteerAngle[frontRight];
        const double ackermannErrorLeft = std::abs(
            (1.0 / std::tan(leftOuter) - 1.0 / std::tan(leftInner)) - config.trackWidth / config.wheelbase());
        metric("Ackermann left front steer deg", leftInner / degrees);
        metric("Ackermann right front steer deg", leftOuter / degrees);
        metric("Ackermann geometry error left", ackermannErrorLeft);
        check(leftInner > leftOuter && leftInner > 0.5 * config.maxSteerAngle
              && leftOuter < 0.5 * config.maxSteerAngle && ackermannErrorLeft < 1e-9,
              "Ackermann geometry steers inner front wheel more on left turn");
        Vehicle ackRight(config, moving);
        ackRight.step(dt, {-0.5, 0.0, 0.0}, 0.0);
        const double rightOuter = ackRight.state().wheelSteerAngle[frontLeft];
        const double rightInner = ackRight.state().wheelSteerAngle[frontRight];
        const double ackermannErrorRight = std::abs(
            std::abs(1.0 / std::tan(rightOuter) - 1.0 / std::tan(rightInner)) - config.trackWidth / config.wheelbase());
        metric("Ackermann right-turn inner magnitude deg", -rightInner / degrees);
        check(rightInner < rightOuter && rightInner < 0.0 && rightOuter < 0.0
              && std::abs(rightInner + leftInner) < 1e-12
              && std::abs(rightOuter + leftOuter) < 1e-12 && ackermannErrorRight < 1e-9,
              "Ackermann geometry mirrors on right turn");
    }
    {
        // Timestep convergence of the stiff 14-DOF chassis/tire integration:
        // the same 0.5 s cornering maneuver at 1 ms and 0.25 ms must agree.
        Vehicle coarse(config, moving), fine(config, moving);
        for (int step = 0; step < 500; ++step) coarse.step(dt, {0.15, 0, 0}, 300.0);
        for (int step = 0; step < 2000; ++step) fine.step(0.25 * dt, {0.15, 0, 0}, 300.0);
        const double lateralError = std::abs(coarse.state().ay - fine.state().ay)
            / std::max(1.0, std::abs(fine.state().ay));
        const double yawError = std::abs(coarse.state().yawRate - fine.state().yawRate)
            / std::max(0.01, std::abs(fine.state().yawRate));
        metric("vehicle timestep lateral convergence error", lateralError);
        metric("vehicle timestep yaw convergence error", yawError);
        check(lateralError < 0.02 && yawError < 0.03, "vehicle timestep convergence on cornering");
    }
    {
        // Aerodynamic downforce must add its analytical vertical load to the
        // tire normal-load sum at steady straight speed (invariant: no drag).
        VehicleConfig aero = config;
        aero.downforceArea = 1.2;
        aero.downforceFrontShare = 0.45;
        VehicleState fast = moving;
        fast.vx = 30.0;
        for (int i = 0; i < 4; ++i)
            fast.wheelOmega[static_cast<std::size_t>(i)] = fast.vx / aero.tire.radius;
        Vehicle downforceCar(aero, fast);
        for (int step = 0; step < 3000; ++step) downforceCar.step(dt, {}, 0.0);
        const auto& state = downforceCar.state();
        double normalSum = 0.0;
        for (double load : state.normalLoad) normalSum += load;
        const double speed = state.speed();
        const double expectedDownforce = 0.5 * aero.airDensity * aero.downforceArea * speed * speed;
        const double errorFraction = std::abs(normalSum - (aero.mass * 9.81 + expectedDownforce))
                                   / (aero.mass * 9.81 + expectedDownforce);
        metric("aero downforce normal-load error fraction", errorFraction);
        metric("aero downforce at speed N", expectedDownforce);
        check(expectedDownforce > 500.0 && errorFraction < 0.01,
              "downforce adds analytical vertical tire load");
    }
    {
        // Per-wheel stability-control brake torque slows the car and is
        // validated like the service brake; negative capacity is rejected.
        Vehicle escCar(config, moving);
        VehicleInput escInput;
        escInput.escBrakeTorque = {3000.0, 3000.0, 3000.0, 3000.0};
        for (int step = 0; step < 400; ++step) escCar.step(dt, escInput, 0.0);
        metric("ESC brake final speed m/s", escCar.state().speed());
        check(escCar.state().speed() < 19.5 && std::isfinite(escCar.state().vx),
              "ESC per-wheel brake torque decelerates vehicle");
        VehicleInput invalidEsc;
        invalidEsc.escBrakeTorque[0] = -1.0;
        bool rejectedEsc = false;
        try { escCar.step(dt, invalidEsc, 0.0); }
        catch (const std::invalid_argument&) { rejectedEsc = true; }
        check(rejectedEsc, "negative ESC brake torque rejected");
    }
    {
        // Barrier contact pushes the car inward and dissipates outward motion.
        VehicleState wallState;
        wallState.vx = 5.0;
        wallState.vy = 10.0;
        Vehicle wallCar(config, wallState);
        wallCar.applyBarrierImpulse(0.0, -1.0, 0.25);
        const auto& state = wallCar.state();
        metric("barrier lateral velocity after impact m/s", state.vy);
        metric("barrier tangential velocity after impact m/s", state.vx);
        check(std::abs(state.y + 0.25) < 1e-9 && state.vy < 0.0
              && std::abs(state.vy + 1.5) < 1e-9 && std::abs(state.vx - 4.0) < 1e-9,
              "barrier penetration correction and dissipative impulse");
        bool invalidWall = false;
        try { wallCar.applyBarrierImpulse(0.0, 0.0, 0.1); }
        catch (const std::invalid_argument&) { invalidWall = true; }
        check(invalidWall, "barrier normal validation");
    }
}

void trackTest() {
    TrackConfig circle;
    circle.width = 12.0;
    for (int i = 0; i < 360; ++i) {
        const double angle = 2 * pi * i / 360.0;
        circle.centerline.push_back({100.0 * std::cos(angle), 100.0 * std::sin(angle)});
    }
    circle.validate();
    Track track(circle);
    metric("track circle length error fraction", std::abs(track.length() - 2 * pi * 100.0) / (2 * pi * 100.0));
    check(std::abs(track.length() - 2 * pi * 100.0) / (2 * pi * 100.0) < 0.02, "closed track length");
    const auto start = track.sample(0.0);
    const auto quarter = track.sample(0.25 * track.length());
    check(std::hypot(start.x - 100.0, start.y) < 1e-6
          && std::hypot(quarter.x, quarter.y - 100.0) < 3.0, "track arc-length sampling");
    const auto inside = track.project(103.0, 0.0);
    const auto outside = track.project(107.0, 0.0);
    check(std::abs(std::abs(inside.lateral) - 3.0) < 1e-3 && std::abs(inside.distance - 3.0) < 1e-6,
          "track lateral projection");
    check(track.onTrack(inside.lateral) && !track.onTrack(outside.lateral)
          && track.surfaceGrip(outside.lateral) == circle.offTrackGrip, "track limits and grip");
    check(!track.beyondBarrier(17.0) && track.beyondBarrier(19.0)
          && std::abs(track.barrierLimit() - 18.0) < 1e-12, "track barrier run-off limits");
    bool invalidTrack = false, invalidTimer = false;
    try {
        TrackConfig bad;
        bad.centerline = {{0, 0}, {1, 0}};
        bad.validate();
    } catch (const std::invalid_argument&) { invalidTrack = true; }
    try { LapTimer timer(-1); }
    catch (const std::invalid_argument&) { invalidTimer = true; }
    check(invalidTrack && invalidTimer, "track configuration validation");

    LapTimer timer(track.length());
    const double length = track.length();
    auto result = timer.update(0.0, 0.95 * length, true);
    check(!result.lapCompleted && !timer.currentLapTime(), "lap timer pre-start");
    result = timer.update(0.1, 0.05 * length, true);
    check(!result.lapCompleted && timer.currentLapTime() >= 0, "lap timer start crossing");
    timer.update(5.0, 0.5 * length, true);
    timer.update(10.0, 0.95 * length, true);
    result = timer.update(10.9, 0.05 * length, true);
    metric("lap timer completed time", result.lapTime);
    check(result.lapCompleted && std::abs(result.lapTime - 10.8) < 1e-9
          && timer.lapCount() == 1 && std::abs(timer.bestLapTime() - 10.8) < 1e-9,
          "lap timing and best lap");
    const auto wrongWay = timer.update(11.0, 0.95 * length, true);
    check(wrongWay.wrongWay, "lap timer wrong-way detection");

    // 3D track centerline: elevation, banking, surface normal/height and grip.
    TrackConfig banked;
    banked.width = 12.0;
    banked.surfaceGrip = 1.0;
    banked.offTrackGrip = 0.45;
    banked.centerline = {
        {0.0, 0.0, 0.0, 0.0},
        {100.0, 0.0, 2.0, 0.10},
        {100.0, 100.0, 2.0, 0.10},
        {0.0, 100.0, 0.0, 0.0},
    };
    banked.validate();
    Track bankedTrack(banked);
    const auto bankedLength = bankedTrack.length();
    metric("3D track length m", bankedLength);
    check(bankedLength > 400.0 && std::abs(bankedLength - std::sqrt(100.0 * 100.0 + 2.0 * 2.0) * 2.0 - 200.0) < 1e-6,
          "3D track arc length includes elevation");
    const auto bankedSample = bankedTrack.sample(0.0);
    check(std::abs(bankedSample.z) < 1e-12 && std::abs(bankedSample.banking) < 1e-12,
          "3D track start sample");
    const auto bankedMid = bankedTrack.sample(bankedTrack.length() * 0.25);
    check(bankedMid.x > 99.0 && bankedMid.z > 1.0 && bankedMid.tangentZ > 0.0,
          "3D track elevation sampling");
    const auto centerSurface = bankedTrack.surface(50.0, 0.0);
    const auto leftSurface = bankedTrack.surface(50.0, 3.0);
    const auto rightSurface = bankedTrack.surface(50.0, -3.0);
    const auto offSurface = bankedTrack.surface(50.0, 8.0);
    metric("3D banked center height m", centerSurface.height);
    metric("3D banked surface normal z", centerSurface.normalZ);
    check(std::abs(centerSurface.height - 1.0) < 0.1
          && leftSurface.height > centerSurface.height && rightSurface.height < centerSurface.height
          && std::abs(leftSurface.height - centerSurface.height - 3.0 * std::tan(centerSurface.banking)) < 1e-6
          && centerSurface.normalZ < 1.0 && centerSurface.normalZ > 0.9
          && centerSurface.grip == banked.surfaceGrip && offSurface.grip == banked.offTrackGrip,
          "3D banked track surface and grip");
    bool invalidBanking = false;
    try { TrackConfig bad = banked; bad.centerline[0].banking = 2.0; bad.validate(); }
    catch (const std::invalid_argument&) { invalidBanking = true; }
    check(invalidBanking, "3D track banking validation");
}

void driveSession(const EngineConfig& cfg) {
    DriveOptions options;
    options.threads = defaultWorkerCount();
    {
        bool invalidStep = false;
        bool invalidSeed = false;
        try { DriveOptions bad = options; bad.vehicleStep = 0.0; DriveSession rejected(cfg, {}, {}, defaultTrackConfig(), bad); }
        catch (const std::invalid_argument&) { invalidStep = true; }
        try { DriveOptions bad = options; bad.seededBestLap = -1.0; DriveSession rejected(cfg, {}, {}, defaultTrackConfig(), bad); }
        catch (const std::invalid_argument&) { invalidSeed = true; }
        check(invalidStep && invalidSeed, "invalid multirate vehicle step and seeded best lap rejected");
        DriveOptions seeded = options;
        seeded.seededBestLap = 42.25;
        DriveSession seededSession(cfg, {}, {}, defaultTrackConfig(), seeded);
        check(seededSession.telemetry().bestLapTime == 42.25,
              "drive session carries seeded best lap");
    }
    DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
    check(session.gear() == 1 && session.targetGear() == 1 && session.telemetry().laps == 0,
          "drive session initial state");
    check(!session.offTrack() && std::abs(session.vehicleState().speed()) < 1e-12,
          "drive session starts at rest on the line");

    std::size_t callbacks = 0;
    double previousStamp = 0;
    bool monotonic = true;
    Acoustics mixer(48000, 1.65, 0, cfg.intakeBranches() == 2);
    std::uint64_t audioFrames = 0;
    double audioPeak = 0;
    bool audioFinite = true;
    auto onState = [&](const EngineState& state) {
        if (!(state.time > previousStamp)) monotonic = false;
        previousStamp = state.time;
        ++callbacks;
        const auto frames = mixer.update(state);
        audioFrames += static_cast<std::uint64_t>(frames.count);
        for (int i = 0; i < frames.count; ++i) {
            const auto sample = frames.values[i];
            if (!std::isfinite(sample.left) || !std::isfinite(sample.right)) audioFinite = false;
            audioPeak = std::max({audioPeak, double(std::abs(sample.left)), double(std::abs(sample.right))});
        }
    };

    // Idle start: the starter cranks automatically, settles near idle and
    // auto-hold keeps the stationary car from creeping.
    const double idleStartX = session.vehicleState().x;
    const double idleStartY = session.vehicleState().y;
    for (int i = 0; i < 85; ++i) session.advance(DriverInput{}, 0.02, onState);
    metric("drive idle RPM", session.engineState().rpm());
    metric("drive idle drift m", std::hypot(session.vehicleState().x - idleStartX,
                                            session.vehicleState().y - idleStartY));
    check(session.telemetry().engineRunning && session.engineState().rpm() > 600
          && session.engineState().rpm() < 1300, "drive automatic engine start and idle");
    check(std::hypot(session.vehicleState().x - idleStartX, session.vehicleState().y - idleStartY) < 1e-4
          && session.telemetry().autoHolding && session.telemetry().speed < 1e-3,
          "drive auto-hold prevents idle creep");
    check(callbacks > 100 && monotonic, "drive engine callback per simulation state");

    // Full-throttle straight launch through the automatic clutch and gearbox.
    DriverInput launch;
    launch.throttle = 0.85;
    double upshiftRequestRpm = 0.0;
    int previousTargetGear = session.targetGear();
    for (int i = 0; i < 650; ++i) {
        session.advance(launch, 0.005, onState);
        const auto telemetry = session.telemetry();
        if (previousTargetGear == 1 && telemetry.targetGear == 2 && upshiftRequestRpm == 0.0)
            upshiftRequestRpm = telemetry.rpm;
        previousTargetGear = telemetry.targetGear;
    }
    const auto launched = session.telemetry();
    metric("drive launch speed km/h", launched.speedKmh);
    metric("drive launch RPM", launched.rpm);
    metric("drive launch gear", launched.gear);
    metric("drive launch upshift request RPM", upshiftRequestRpm);
    metric("drive launch audio frames", double(audioFrames));
    check(launched.speedKmh > 40 && launched.gear >= 2 && !launched.offTrack
          && !launched.autoHolding,
          "drive launch, automatic upshift and track retention");
    check(upshiftRequestRpm > 6500.0 && upshiftRequestRpm < 8000.0,
          "sport shift schedule holds gear into the high-RPM power band");
    check(std::isfinite(launched.speed) && std::isfinite(launched.rpm)
          && std::isfinite(session.vehicleState().yawRate)
          && std::isfinite(session.vehicleState().vx) && std::isfinite(session.vehicleState().vy),
          "drive state remains finite");
    check(std::abs(double(audioFrames) - session.time() * 48000) < 2.0 && audioFinite
          && audioPeak > 1e-4 && audioPeak < 1.0, "drive audio callback contract");
    check(session.engine().profile().retries == 0, "drive engine integration stability");

    // Autopilot completes the first corner and stays on the asphalt.
    const double startS = session.projection().s;
    double progressed = startS;
    double maxLateral = 0;
    double maxAutopilotLat = 0;
    double speedAtPeakLat = 0;
    bool anyOffTrack = false;
    for (int i = 0; i < 700; ++i) {
        const auto input = autopilotInput(session);
        session.advance(input, 0.01, onState);
        maxLateral = std::max(maxLateral, std::abs(session.projection().lateral));
        anyOffTrack = anyOffTrack || session.offTrack();
        const auto t = session.telemetry();
        if (std::abs(t.lateralAcceleration) > maxAutopilotLat) {
            maxAutopilotLat = std::abs(t.lateralAcceleration);
            speedAtPeakLat = t.speedKmh;
        }
    }
    const auto driven = session.telemetry();
    double advance = session.projection().s - startS;
    if (advance < 0) advance += session.track().length();
    metric("drive autopilot advance m", advance);
    metric("drive autopilot max lateral m", maxLateral);
    metric("drive autopilot speed km/h", driven.speedKmh);
    metric("drive autopilot lateral acceleration m/s2", driven.lateralAcceleration);
    metric("drive autopilot max lateral acceleration m/s2", maxAutopilotLat);
    metric("drive autopilot speed at peak lateral km/h", speedAtPeakLat);
    metric("drive autopilot actual steer angle deg", driven.steeringAngle / degrees);
    check(std::isfinite(driven.speed) && std::isfinite(driven.rpm) && !anyOffTrack
          && std::isfinite(driven.lateralAcceleration) && std::isfinite(driven.steeringAngle),
          "drive autopilot stays on track with finite telemetry");
    check(advance > 90.0 && maxLateral < 7.0 && maxAutopilotLat > 9.0,
          "drive autopilot makes corner progress with strong lateral grip");
    check(!session.engine().profile().retries, "drive autopilot stability");

    // Reset through the input flag restores vehicle/lap state while the engine keeps running.
    DriverInput reset;
    reset.reset = true;
    session.advance(reset, 0.005, onState);
    const auto afterReset = session.telemetry();
    check(afterReset.speedKmh < 0.01 && afterReset.gear == 1 && afterReset.laps == 0
          && afterReset.lapTime == 0 && !afterReset.offTrack && afterReset.engineRunning,
          "drive reset preserves running engine and resets track state");

    // Manual steering command changes heading after the launch.
    for (int i = 0; i < 260; ++i) session.advance(launch, 0.005, onState);
    const double yawBefore = session.vehicleState().yaw;
    DriverInput corner;
    corner.throttle = 0.4;
    corner.steer = 1.0;
    for (int i = 0; i < 160; ++i) session.advance(corner, 0.005, onState);
    const auto cornerTelemetry = session.telemetry();
    metric("drive manual steer yaw change rad", session.vehicleState().yaw - yawBefore);
    metric("drive manual steer yaw target rad/s", cornerTelemetry.yawRateTarget);
    metric("drive manual steer actual yaw rate rad/s", session.vehicleState().yawRate);
    metric("drive manual steer trim deg", cornerTelemetry.steeringTrim / degrees);
    metric("drive manual steer wheel angle deg", cornerTelemetry.steeringAngle / degrees);
    check(session.vehicleState().yaw > yawBefore + 0.05, "drive manual left steering yaws vehicle");
    check(cornerTelemetry.yawRateTarget > 0.0 && session.vehicleState().yawRate > 0.0
          && cornerTelemetry.steeringAngle > 0.0
          && cornerTelemetry.steeringAngle < 0.55 * session.vehicle().config().maxSteerAngle,
          "speed-sensitive yaw-rate steering limits high-speed wheel angle");
    check(std::isfinite(session.vehicleState().vx) && std::isfinite(session.vehicleState().vy),
          "drive manual steering finite");

    // Sequential transmission: E/Q shifts without a clutch pedal, no automatic
    // upshift, and auto-hold/launch assist remain active.
    DriveOptions manualOptions;
    manualOptions.gearbox = GearboxType::sequential;
    manualOptions.threads = options.threads;
    DriveSession manual(cfg, {}, {}, defaultTrackConfig(), manualOptions);
    for (int i = 0; i < 40; ++i) manual.advance(DriverInput{}, 0.02);
    DriverInput sequentialLaunch;
    sequentialLaunch.clutch = 1.0; // released: no clutch needed for sequential shifting
    sequentialLaunch.throttle = 0.85;
    for (int i = 0; i < 200; ++i) manual.advance(sequentialLaunch, 0.005);
    DriverInput request = sequentialLaunch;
    request.shiftUp = true;
    manual.advance(request, 0.005);
    check(manual.targetGear() == 2 && manual.gear() == 1 && manual.shifting(),
          "manual upshift requests next gear");
    request.shiftUp = false;
    for (int i = 0; i < 60; ++i) manual.advance(request, 0.005);
    metric("manual shift gear after timer", manual.gear());
    check(manual.gear() == 2 && !manual.shifting(), "manual upshift engages after shift time");

    // Braking to rest declutches before the engine is dragged into the rough
    // 600-800 RPM band, then auto-hold keeps the car stationary.
    DriverInput stopping;
    stopping.clutch = 1.0;
    stopping.brake = 1.0;
    double minimumBrakingRpm = 1e9;
    for (int i = 0; i < 600; ++i) {
        manual.advance(stopping, 0.005);
        minimumBrakingRpm = std::min(minimumBrakingRpm, manual.telemetry().rpm);
    }
    metric("manual braking minimum RPM", minimumBrakingRpm);
    metric("manual braking final speed km/h", manual.telemetry().speedKmh);
    check(manual.telemetry().speedKmh < 1.0 && minimumBrakingRpm > 780.0
          && manual.telemetry().autoHolding,
          "braking declutches before low-RPM bogging and auto-hold engages");
    const double holdX = manual.vehicleState().x;
    const double holdY = manual.vehicleState().y;
    for (int i = 0; i < 100; ++i) manual.advance(DriverInput{}, 0.005);
    metric("post-braking auto-hold drift m", std::hypot(manual.vehicleState().x - holdX,
                                                        manual.vehicleState().y - holdY));
    check(std::hypot(manual.vehicleState().x - holdX, manual.vehicleState().y - holdY) < 1e-3
          && manual.telemetry().speed < 0.05,
          "auto-hold keeps car stationary after braking");

    // Direct reverse request engages gear R near standstill, drives backward,
    // brakes to rest, and shifts back to 1st for forward motion. Requests at
    // higher forward speed are rejected.
    const double reverseStartX = manual.vehicleState().x;
    DriverInput reverseRequest;
    reverseRequest.reverse = true;
    manual.advance(reverseRequest, 0.005);
    for (int i = 0; i < 25; ++i) manual.advance(DriverInput{}, 0.005);
    metric("manual reverse gear after request", manual.gear());
    check(manual.gear() == -1 && manual.telemetry().gear == -1,
          "direct reverse request engages gear R near standstill");
    DriverInput backing;
    backing.clutch = 1.0;
    backing.throttle = 0.6;
    for (int i = 0; i < 240; ++i) manual.advance(backing, 0.005);
    metric("reverse speed km/h", manual.telemetry().speedKmh);
    metric("reverse longitudinal velocity m/s", manual.vehicleState().vx);
    metric("reverse displacement m", manual.vehicleState().x - reverseStartX);
    check(manual.vehicleState().vx < -1.0 && manual.vehicleState().x < reverseStartX - 0.5
          && manual.gear() == -1,
          "reverse gear drives the car backward");
    DriverInput stopReverse;
    stopReverse.brake = 1.0;
    for (int i = 0; i < 400; ++i) manual.advance(stopReverse, 0.005);
    check(manual.telemetry().speedKmh < 1.0 && manual.gear() == -1,
          "braking stops reverse motion");
    DriverInput shiftOutOfReverse;
    shiftOutOfReverse.shiftUp = true;
    manual.advance(shiftOutOfReverse, 0.005);
    for (int i = 0; i < 25; ++i) manual.advance(DriverInput{}, 0.005);
    metric("gear after upshift from reverse", manual.gear());
    check(manual.gear() == 1, "upshift from R selects first gear");
    DriverInput forwardDrive;
    forwardDrive.clutch = 1.0;
    forwardDrive.throttle = 0.5;
    const double forwardStartX = manual.vehicleState().x;
    for (int i = 0; i < 240; ++i) manual.advance(forwardDrive, 0.005);
    metric("forward speed after reverse km/h", manual.telemetry().speedKmh);
    check(manual.vehicleState().vx > 1.0 && manual.vehicleState().x > forwardStartX + 0.5
          && manual.gear() == 1,
          "first gear drives forward after reverse");
    DriverInput invalidReverse;
    invalidReverse.clutch = 1.0;
    invalidReverse.reverse = true;
    invalidReverse.throttle = 0.5;
    manual.advance(invalidReverse, 0.005);
    for (int i = 0; i < 25; ++i) manual.advance(forwardDrive, 0.005);
    check(manual.gear() == 1 && manual.targetGear() == 1,
          "reverse request rejected while moving forward");

    // Full manual transmission: the clutch pedal (input.clutch below 0.5)
    // disengages, sequential up/downshift requests require the clutch, and
    // releasing it allows an auto-assisted launch without an automatic shift.
    DriveOptions fullManual;
    fullManual.gearbox = GearboxType::manual;
    fullManual.threads = options.threads;
    DriveSession stick(cfg, {}, {}, defaultTrackConfig(), fullManual);
    DriverInput pedalDown; // default clutch = 0, fully pressed/disengaged
    for (int i = 0; i < 85; ++i) stick.advance(pedalDown, 0.02);
    check(stick.telemetry().engineRunning && stick.engineState().rpm() > 600
          && stick.telemetry().clutch < 0.05 && std::abs(stick.vehicleState().speed()) < 1e-3,
          "manual clutch start idles disengaged");
    DriverInput stickLaunch;
    stickLaunch.clutch = 1.0;
    stickLaunch.throttle = 0.85;
    for (int i = 0; i < 240; ++i) stick.advance(stickLaunch, 0.005);
    const auto manualLaunch = stick.telemetry();
    metric("full manual launch speed km/h", manualLaunch.speedKmh);
    metric("full manual launch RPM", manualLaunch.rpm);
    metric("full manual launch clutch", manualLaunch.clutch);
    check(manualLaunch.gear == 1 && manualLaunch.targetGear == 1 && manualLaunch.speedKmh > 25
          && manualLaunch.clutch > 0.85 && !manualLaunch.autoHolding,
          "full manual launch stays in selected gear and engages clutch");
    DriverInput deniedShift = stickLaunch;
    deniedShift.shiftUp = true;
    stick.advance(deniedShift, 0.005);
    check(stick.gear() == 1 && stick.targetGear() == 1 && !stick.shifting(),
          "manual shift without clutch pedal is rejected");
    DriverInput clutchedShift;
    clutchedShift.clutch = 0.0;
    clutchedShift.shiftUp = true;
    stick.advance(clutchedShift, 0.005);
    check(stick.targetGear() == 2 && stick.gear() == 1 && stick.shifting(),
          "manual upshift with clutch pedal requests next gear");
    clutchedShift.shiftUp = false;
    for (int i = 0; i < 30; ++i) stick.advance(clutchedShift, 0.005);
    check(stick.gear() == 2 && !stick.shifting() && stick.telemetry().clutch < 0.05,
          "clutched upshift engages after shift time with clutch held");
    DriverInput manualSecond;
    manualSecond.clutch = 1.0;
    manualSecond.throttle = 0.85;
    for (int i = 0; i < 120; ++i) stick.advance(manualSecond, 0.005);
    metric("full manual second speed km/h", stick.telemetry().speedKmh);
    check(stick.gear() == 2 && stick.targetGear() == 2 && stick.telemetry().clutch > 0.85
          && stick.telemetry().speedKmh > manualLaunch.speedKmh,
          "manual second gear accelerates after clutch release");
    DriverInput clutchedDown;
    clutchedDown.clutch = 0.0;
    clutchedDown.brake = 0.3;
    clutchedDown.shiftDown = true;
    stick.advance(clutchedDown, 0.005);
    check(stick.targetGear() == 1 && stick.shifting(),
          "manual downshift requires clutch and passes shift timer");
    clutchedDown.shiftDown = false;
    for (int i = 0; i < 30; ++i) stick.advance(clutchedDown, 0.005);
    check(stick.gear() == 1 && !stick.shifting(), "manual downshift engages after shift time");
    check(stick.engine().profile().retries == 0, "manual clutch transmission stability");

    // Gearbox catalog and DCT: automatic shifting plus clutch-free E/Q
    // override, with a fast shift timer and a temporary manual hold.
    bool gearboxCatalog = gearboxPresets.size() == 4;
    for (const auto& preset : gearboxPresets) {
        GearboxType parsed = GearboxType::automatic;
        gearboxCatalog = gearboxCatalog && parseGearbox(preset.id, parsed)
            && parsed == preset.type && !gearboxId(preset.type).empty()
            && !gearboxLabel(preset.type).empty();
    }
    GearboxType invalidGearbox = GearboxType::automatic;
    check(gearboxCatalog && !parseGearbox("unknown-gearbox", invalidGearbox),
          "gearbox catalog parses all four types and rejects unknown ids");
    DriveOptions dctOptions;
    dctOptions.gearbox = GearboxType::dct;
    dctOptions.threads = options.threads;
    DriveSession dct(cfg, {}, {}, defaultTrackConfig(), dctOptions);
    for (int i = 0; i < 85; ++i) dct.advance(DriverInput{}, 0.02);
    DriverInput dctLaunch;
    dctLaunch.throttle = 0.85;
    double dctAutoUpshiftRpm = 0.0;
    int previousDctTarget = dct.targetGear();
    for (int i = 0; i < 650; ++i) {
        dct.advance(dctLaunch, 0.005);
        const auto telemetry = dct.telemetry();
        if (previousDctTarget == 1 && telemetry.targetGear == 2 && dctAutoUpshiftRpm == 0.0)
            dctAutoUpshiftRpm = telemetry.rpm;
        previousDctTarget = telemetry.targetGear;
    }
    const auto dctTelemetry = dct.telemetry();
    metric("DCT auto upshift request RPM", dctAutoUpshiftRpm);
    metric("DCT launch speed km/h", dctTelemetry.speedKmh);
    metric("DCT launch gear", dctTelemetry.gear);
    check(dctTelemetry.gear >= 2 && dctAutoUpshiftRpm > 6500.0 && dctAutoUpshiftRpm < 8000.0
          && dctTelemetry.speedKmh > 40.0,
          "DCT shifts automatically without a clutch");
    for (int i = 0; i < 40 && dct.shifting(); ++i) dct.advance(dctLaunch, 0.005);
    const int dctGearBeforeOverride = dct.gear();
    DriverInput dctOverride = dctLaunch;
    dctOverride.clutch = 1.0; // released: DCT needs no clutch input
    dctOverride.shiftDown = true;
    dct.advance(dctOverride, 0.005);
    check(dct.targetGear() == dctGearBeforeOverride - 1 && dct.shifting(),
          "DCT accepts clutch-free E/Q override");
    dctOverride.shiftDown = false;
    for (int i = 0; i < 8; ++i) dct.advance(dctOverride, 0.005);
    metric("DCT override gear after 0.04 s", dct.gear());
    check(dct.gear() == dctGearBeforeOverride - 1 && !dct.shifting(),
          "DCT override completes faster than the 0.08 s automatic shift");
    check(dct.engine().profile().retries == 0, "DCT shift stability");

    // Elevated banked 3D oval: the session places the car on the local
    // surface plane and keeps the 14-DOF state finite while driving.
    TrackConfig bankedOval = defaultTrackConfig();
    for (auto& point : bankedOval.centerline) {
        point.z = 1.2;
        point.banking = 0.05;
    }
    bankedOval.validate();
    DriveSession elevatedSession(cfg, {}, {}, bankedOval, options);
    const VehicleConfig vehicleDefaults;
    metric("elevated session start z m", elevatedSession.vehicleState().z);
    check(std::abs(elevatedSession.vehicleState().z - (1.2 + vehicleDefaults.cgHeight)) < 1e-9,
          "drive session starts on elevated 3D track surface");
    DriverInput startThrottle;
    startThrottle.throttle = 0.5;
    for (int i = 0; i < 40; ++i) elevatedSession.advance(startThrottle, 0.005);
    const auto& elevatedState = elevatedSession.vehicleState();
    check(std::isfinite(elevatedState.z) && elevatedState.z > 1.4 && std::isfinite(elevatedState.roll)
          && std::isfinite(elevatedState.pitch) && std::isfinite(elevatedState.vx)
          && elevatedState.normalLoad[frontLeft] > 0 && elevatedState.normalLoad[rearRight] > 0
          && !elevatedSession.offTrack(),
          "drive session runs on elevated banked 3D surface");
}

void driveAssistToggles(const EngineConfig& cfg) {
    // Catalog, defaults, parser and rejection coverage.
    check(driveAssistPresets.size() == driveAssistCount && driveAssistCount == 6,
          "assist catalog exposes six existing systems");
    bool uniqueIds = true;
    for (std::size_t i = 0; i < driveAssistPresets.size(); ++i) {
        const auto& info = driveAssistPresets[i];
        uniqueIds = uniqueIds && !info.id.empty() && !info.label.empty()
            && !info.shortLabel.empty() && !info.description.empty();
        DriveAssist parsed{};
        check(parseDriveAssist(info.id, parsed) && parsed == info.assist,
              "assist catalog id resolves");
        for (std::size_t j = i + 1; j < driveAssistPresets.size(); ++j)
            uniqueIds = uniqueIds && driveAssistPresets[j].id != info.id
                && driveAssistPresets[j].shortLabel != info.shortLabel;
    }
    check(uniqueIds, "assist catalog ids and short labels are unique");
    DriveAssist parsedAssist{};
    check(parseDriveAssist("TC", parsedAssist) && parsedAssist == DriveAssist::tractionControl
          && parseDriveAssist("Anti-Lock-Brakes", parsedAssist) && parsedAssist == DriveAssist::antiLockBrakes
          && parseDriveAssist("stability", parsedAssist) && parsedAssist == DriveAssist::stabilityAssist
          && parseDriveAssist("steering", parsedAssist) && parsedAssist == DriveAssist::steeringYawRateAssist
          && parseDriveAssist("autohold", parsedAssist) && parsedAssist == DriveAssist::autoHold
          && parseDriveAssist("idle-governor", parsedAssist) && parsedAssist == DriveAssist::idleAssist,
          "assist parser accepts case-insensitive canonical ids and aliases");
    check(!parseDriveAssist("unknown-assist", parsedAssist) && !parseDriveAssist("", parsedAssist),
          "assist parser rejects unknown names");
    bool enabled = false;
    check(parseDriveAssistToggle("TC=On", parsedAssist, enabled)
          && parsedAssist == DriveAssist::tractionControl && enabled
          && parseDriveAssistToggle("idle-assist=OFF", parsedAssist, enabled)
          && parsedAssist == DriveAssist::idleAssist && !enabled
          && parseDriveAssistToggle("auto-hold=on", parsedAssist, enabled)
          && parsedAssist == DriveAssist::autoHold && enabled,
          "assist NAME=on|off parser handles case and both values");
    for (const std::string_view invalid : {"tc=maybe", "tc=", "=on", "tc", "unknown=on", "tc=on=off", "abs=2"}) {
        bool rejected = !parseDriveAssistToggle(invalid, parsedAssist, enabled);
        check(rejected, "assist NAME=on|off parser rejects invalid declarations");
    }
    const DriveAssistSettings defaults;
    check(defaults.tractionControl && defaults.antiLockBrakes && defaults.stabilityAssist
          && defaults.steeringYawRateAssist && defaults.autoHold && defaults.idleAssist,
          "all six assist defaults are enabled");
    const DriveOptions defaultOptions;
    check(defaultOptions.tractionControl && defaultOptions.antiLockBrakes
          && defaultOptions.stabilityAssist && defaultOptions.steeringYawRateAssist
          && defaultOptions.autoHold && defaultOptions.idleAssist,
          "DriveOptions defaults keep all assists enabled");
    DriveAssistSettings toggled;
    for (const auto& info : driveAssistPresets) {
        setDriveAssistEnabled(toggled, info.assist, false);
        check(!driveAssistEnabled(toggled, info.assist), "assist settings toggle each system off");
        setDriveAssistEnabled(toggled, info.assist, true);
        check(driveAssistEnabled(toggled, info.assist), "assist settings toggle each system on");
    }
    DriveOptions baseOptions;
    baseOptions.threads = defaultWorkerCount();
    {
        DriveOptions withOptions = baseOptions;
        withOptions.tractionControl = false;
        withOptions.stabilityAssist = false;
        withOptions.idleAssist = false;
        DriveSession initial(cfg, {}, {}, defaultTrackConfig(), withOptions);
        const auto telemetry = initial.telemetry();
        check(!initial.assistEnabled(DriveAssist::tractionControl)
              && initial.assistEnabled(DriveAssist::antiLockBrakes)
              && !initial.assistEnabled(DriveAssist::stabilityAssist)
              && initial.assistEnabled(DriveAssist::steeringYawRateAssist)
              && initial.assistEnabled(DriveAssist::autoHold)
              && !initial.assistEnabled(DriveAssist::idleAssist)
              && !telemetry.assistTractionControl && telemetry.assistAntiLockBrakes
              && !telemetry.assistStability && telemetry.assistSteeringYawRate
              && telemetry.assistAutoHold && !telemetry.assistIdle,
              "DriveOptions initial assist states propagate to session and telemetry");
        DriveAssistSettings off;
        off.tractionControl = off.antiLockBrakes = off.stabilityAssist = false;
        off.steeringYawRateAssist = off.autoHold = off.idleAssist = false;
        initial.setAssists(off);
        check(initial.assists() == off && !initial.telemetry().assistAutoHold,
              "runtime setAssists updates all six flags atomically");
        initial.setAssists(DriveAssistSettings{});
        check(initial.assists() == DriveAssistSettings{}, "runtime assists round-trip");
    }

    // Idle assist: drive-mode governor target (1.08 * idle) vs standalone idle
    // target through the same normalized PI controller.
    auto runIdle = [&](bool idleAssist) {
        DriveOptions options = baseOptions;
        options.idleAssist = idleAssist;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
        for (int i = 0; i < 800; ++i) session.advance(DriverInput{}, 0.005);
        const auto telemetry = session.telemetry();
        check(telemetry.engineRunning && telemetry.assistIdle == idleAssist,
              "idle assist scenario keeps engine running and reports toggle state");
        check(session.engine().profile().retries == 0, "idle assist scenario numerical stability");
        return telemetry.rpm;
    };
    const double idleRpmAssist = runIdle(true);
    const double idleRpmNoAssist = runIdle(false);
    metric("assist idle on RPM", idleRpmAssist);
    metric("assist idle off RPM", idleRpmNoAssist);
    check(idleRpmAssist > idleRpmNoAssist + 25.0
          && idleRpmNoAssist > 0.85 * cfg.idleRpm && idleRpmAssist < 1.35 * cfg.idleRpm,
          "idle assist changes drive idle governor target deterministically");

    // Auto-hold: a short low-speed pulse leaves the car rolling below the
    // 0.45 m/s hold threshold; auto-hold stops/holds it, off keeps rolling.
    struct AutoHoldResult { double speed{}, distance{}, x{}, y{}; bool holding{}; };
    auto runAutoHoldPulse = [&](bool autoHold) {
        DriveOptions options = baseOptions;
        options.autoHold = autoHold;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
        for (int i = 0; i < 360; ++i) session.advance(DriverInput{}, 0.005);
        DriverInput pulse;
        pulse.throttle = 0.06;
        for (int i = 0; i < 60; ++i) session.advance(pulse, 0.005);
        const double startX = session.vehicleState().x;
        const double startY = session.vehicleState().y;
        for (int i = 0; i < 400; ++i) session.advance(DriverInput{}, 0.005);
        const auto telemetry = session.telemetry();
        check(session.engine().profile().retries == 0, "auto-hold scenario numerical stability");
        return AutoHoldResult{telemetry.speed,
                              std::hypot(session.vehicleState().x - startX,
                                         session.vehicleState().y - startY),
                              session.vehicleState().x, session.vehicleState().y,
                              telemetry.autoHolding};
    };
    const auto holdOn = runAutoHoldPulse(true);
    const auto holdOff = runAutoHoldPulse(false);
    metric("assist auto-hold on speed m/s", holdOn.speed);
    metric("assist auto-hold off speed m/s", holdOff.speed);
    metric("assist auto-hold on coast distance m", holdOn.distance);
    metric("assist auto-hold off coast distance m", holdOff.distance);
    check(holdOn.holding && holdOn.speed < 1e-3 && holdOn.distance < 0.15
          && !holdOff.holding && holdOff.speed > 0.2 && holdOff.distance > 0.4,
          "auto-hold stops and holds low-speed roll; off allows continued rolling");

    // Traction control: RWD full-throttle launch after warm idle. Off permits
    // higher driven-wheel slip and slower acceleration.
    DrivelineConfig rwd;
    rwd.layout = DriveLayout::rearWheelDrive;
    struct TractionResult { double maxRearSlip{}, speedKmh{}, rpm{}; };
    auto runTraction = [&](bool tractionControl) {
        DriveOptions options = baseOptions;
        options.tractionControl = tractionControl;
        DriveSession session(cfg, rwd, {}, defaultTrackConfig(), options);
        for (int i = 0; i < 360; ++i) session.advance(DriverInput{}, 0.005);
        DriverInput launch;
        launch.throttle = 1.0;
        TractionResult result;
        for (int i = 0; i < 400; ++i) {
            session.advance(launch, 0.005);
            const auto telemetry = session.telemetry();
            result.maxRearSlip = std::max({result.maxRearSlip,
                std::abs(telemetry.wheelSlipRatio[rearLeft]),
                std::abs(telemetry.wheelSlipRatio[rearRight])});
            check(telemetry.assistTractionControl == tractionControl,
                  "traction-control scenario reports toggle state");
        }
        const auto telemetry = session.telemetry();
        result.speedKmh = telemetry.speedKmh;
        result.rpm = telemetry.rpm;
        check(std::isfinite(telemetry.speedKmh) && std::isfinite(telemetry.rpm)
              && session.engine().profile().retries == 0,
              "traction-control scenario finite with no retries");
        return result;
    };
    const auto tractionOn = runTraction(true);
    const auto tractionOff = runTraction(false);
    metric("assist TC on max rear slip", tractionOn.maxRearSlip);
    metric("assist TC off max rear slip", tractionOff.maxRearSlip);
    metric("assist TC on launch speed km/h", tractionOn.speedKmh);
    metric("assist TC off launch speed km/h", tractionOff.speedKmh);
    check(tractionOff.maxRearSlip > tractionOn.maxRearSlip + 0.15
          && tractionOn.speedKmh > tractionOff.speedKmh + 1.0,
          "traction control limits driven-wheel slip and improves launch");

    // ABS: full-throttle run then full brake. Off locks the wheels (slip near
    // -1, wheel spin near zero); on modulates brake release and keeps rolling.
    struct BrakeResult { double minSlip{}, finalSpeedKmh{}, finalOmega{}; };
    auto runBraking = [&](bool antiLockBrakes) {
        DriveOptions options = baseOptions;
        options.antiLockBrakes = antiLockBrakes;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
        for (int i = 0; i < 360; ++i) session.advance(DriverInput{}, 0.005);
        DriverInput launch;
        launch.throttle = 1.0;
        for (int i = 0; i < 600; ++i) session.advance(launch, 0.005);
        DriverInput braking;
        braking.brake = 1.0;
        BrakeResult result;
        result.minSlip = 1e9;
        for (int i = 0; i < 300; ++i) {
            session.advance(braking, 0.005);
            const auto telemetry = session.telemetry();
            for (const double slip : telemetry.wheelSlipRatio)
                result.minSlip = std::min(result.minSlip, slip);
            check(telemetry.assistAntiLockBrakes == antiLockBrakes,
                  "ABS scenario reports toggle state");
        }
        const auto telemetry = session.telemetry();
        result.finalSpeedKmh = telemetry.speedKmh;
        for (const double omega : telemetry.wheelOmega)
            result.finalOmega = std::max(result.finalOmega, std::abs(omega));
        check(std::isfinite(telemetry.speedKmh) && session.engine().profile().retries == 0,
              "ABS scenario finite with no retries");
        return result;
    };
    const auto absOn = runBraking(true);
    const auto absOff = runBraking(false);
    metric("assist ABS on minimum slip", absOn.minSlip);
    metric("assist ABS off minimum slip", absOff.minSlip);
    metric("assist ABS on final speed km/h", absOn.finalSpeedKmh);
    metric("assist ABS off final speed km/h", absOff.finalSpeedKmh);
    metric("assist ABS on final max wheel omega rad/s", absOn.finalOmega);
    metric("assist ABS off final max wheel omega rad/s", absOff.finalOmega);
    check(absOn.minSlip > -0.5 && absOff.minSlip < -0.9
          && absOn.finalOmega > 1.0 && absOff.finalOmega < 0.2
          && std::abs(absOn.finalSpeedKmh - absOff.finalSpeedKmh) > 2.0,
          "ABS off allows wheel lock/spin-down and changes braking response");

    // Steering yaw-rate assist and ESC: same corner entry with each system
    // individually disabled. Steering off zeroes yaw target/trim but keeps
    // speed-sensitive feedforward steering. ESC off never activates
    // stabilityActive and removes the yaw-error brake vectoring.
    struct CornerResult {
        double finalSteerAngle{}, finalYaw{}, finalSpeedKmh{}, finalLateral{}, finalLatAccel{};
        double maxAbsYawTarget{}, maxAbsTrim{};
        bool sawStabilityActive{}, sawSteeringActive{};
        bool finite{true};
    };
    auto runCorner = [&](bool steeringYawAssist, bool stabilityAssist) {
        DriveOptions options = baseOptions;
        options.steeringYawRateAssist = steeringYawAssist;
        options.stabilityAssist = stabilityAssist;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
        for (int i = 0; i < 360; ++i) session.advance(DriverInput{}, 0.005);
        DriverInput launch;
        launch.throttle = 1.0;
        for (int i = 0; i < 280; ++i) session.advance(launch, 0.005);
        DriverInput corner;
        corner.throttle = 0.3;
        corner.steer = 1.0;
        CornerResult result;
        for (int i = 0; i < 240; ++i) {
            session.advance(corner, 0.005);
            const auto telemetry = session.telemetry();
            if (!steeringYawAssist)
                check(telemetry.yawRateTarget == 0.0 && telemetry.steeringTrim == 0.0,
                      "steering yaw assist off removes yaw-target trim every step");
            result.maxAbsYawTarget = std::max(result.maxAbsYawTarget, std::abs(telemetry.yawRateTarget));
            result.maxAbsTrim = std::max(result.maxAbsTrim, std::abs(telemetry.steeringTrim));
            result.sawStabilityActive = result.sawStabilityActive || telemetry.stabilityActive;
            result.sawSteeringActive = result.sawSteeringActive || telemetry.yawRateTarget != 0.0;
            result.finite = result.finite && std::isfinite(telemetry.steeringAngle)
                && std::isfinite(telemetry.lateralAcceleration) && std::isfinite(telemetry.speed);
            check(telemetry.assistSteeringYawRate == steeringYawAssist
                  && telemetry.assistStability == stabilityAssist,
                  "corner scenario reports steering/ESC toggle state");
        }
        const auto telemetry = session.telemetry();
        result.finalSteerAngle = telemetry.steeringAngle;
        result.finalYaw = session.vehicleState().yaw;
        result.finalSpeedKmh = telemetry.speedKmh;
        result.finalLateral = session.vehicleState().vy;
        result.finalLatAccel = telemetry.lateralAcceleration;
        result.finite = result.finite && session.engine().profile().retries == 0;
        return result;
    };
    const auto cornerDefault = runCorner(true, true);
    const auto cornerNoSteer = runCorner(false, true);
    const auto cornerNoEsc = runCorner(true, false);
    metric("assist default max yaw target rad/s", cornerDefault.maxAbsYawTarget);
    metric("assist default max steering trim rad", cornerDefault.maxAbsTrim);
    metric("assist steering-off final wheel angle deg", cornerNoSteer.finalSteerAngle / degrees);
    metric("assist steering-on final wheel angle deg", cornerDefault.finalSteerAngle / degrees);
    metric("assist steering-on vs off yaw delta rad",
           cornerDefault.finalYaw - cornerNoSteer.finalYaw);
    metric("assist ESC default saw active", cornerDefault.sawStabilityActive ? 1.0 : 0.0);
    metric("assist ESC-off saw active", cornerNoEsc.sawStabilityActive ? 1.0 : 0.0);
    metric("assist ESC on vs off yaw delta rad", cornerDefault.finalYaw - cornerNoEsc.finalYaw);
    check(cornerDefault.finite && cornerNoSteer.finite && cornerNoEsc.finite,
          "assist corner scenarios finite with no retries");
    check(cornerDefault.maxAbsYawTarget > 0.02 && cornerDefault.maxAbsTrim > 1e-4
          && cornerNoSteer.maxAbsYawTarget == 0.0 && cornerNoSteer.maxAbsTrim == 0.0
          && std::abs(cornerNoSteer.finalSteerAngle) > 0.05
          && std::abs(cornerDefault.finalSteerAngle - cornerNoSteer.finalSteerAngle) > 0.01
          && std::abs(cornerDefault.finalYaw - cornerNoSteer.finalYaw) > 0.01,
          "steering yaw-rate assist off removes yaw-target trim while feedforward steering remains");
    metric("assist ESC on vs off lateral accel delta m/s2",
           cornerDefault.finalLatAccel - cornerNoEsc.finalLatAccel);
    metric("assist ESC on final lateral accel m/s2", cornerDefault.finalLatAccel);
    metric("assist ESC off final lateral accel m/s2", cornerNoEsc.finalLatAccel);
    check(cornerDefault.sawStabilityActive && !cornerNoEsc.sawStabilityActive
          && std::abs(cornerDefault.finalYaw - cornerNoEsc.finalYaw) > 0.01
          && std::abs(cornerDefault.finalLatAccel - cornerNoEsc.finalLatAccel) > 0.04,
          "ESC off disables stability brake vectoring and changes corner response");

    // Live runtime toggle mid-drive: changing assists between advance() calls
    // preserves time, position, gear, engine and drivetrain state exactly and
    // repeated identical toggle schedules remain bit-identical.
    DriveSession liveA(cfg, {}, {}, defaultTrackConfig(), baseOptions);
    DriveSession liveB(cfg, {}, {}, defaultTrackConfig(), baseOptions);
    DriverInput warm;
    for (int i = 0; i < 360; ++i) {
        liveA.advance(warm, 0.005);
        liveB.advance(warm, 0.005);
    }
    DriverInput drive;
    drive.throttle = 0.65;
    drive.steer = 0.15;
    for (int i = 0; i < 120; ++i) {
        liveA.advance(drive, 0.005);
        liveB.advance(drive, 0.005);
    }
    const double beforeTime = liveA.time();
    const auto beforeVehicle = liveA.vehicleState();
    const auto beforeEngine = liveA.engineState();
    const int beforeGear = liveA.gear();
    const auto beforeOutput = liveA.drivelineOutput();
    check(beforeTime > 2.0 && std::abs(beforeVehicle.x + 70.0) > 0.5 && liveA.gear() >= 1,
          "live toggle baseline is moving mid-session");
    const std::array<DriveAssist, driveAssistCount> toggleOrder{
        DriveAssist::tractionControl, DriveAssist::antiLockBrakes,
        DriveAssist::stabilityAssist, DriveAssist::steeringYawRateAssist,
        DriveAssist::autoHold, DriveAssist::idleAssist};
    DriveAssistSettings liveSettings;
    for (const auto assist : toggleOrder) {
        setDriveAssistEnabled(liveSettings, assist, false);
        liveA.setAssistEnabled(assist, false);
        liveB.setAssistEnabled(assist, false);
        check(!liveA.assistEnabled(assist) && liveA.assists() == liveSettings,
              "runtime assist toggle updates state without advance");
    }
    const auto afterToggleTelemetry = liveA.telemetry();
    check(liveA.time() == beforeTime
          && liveA.vehicleState().x == beforeVehicle.x
          && liveA.vehicleState().y == beforeVehicle.y
          && liveA.vehicleState().yaw == beforeVehicle.yaw
          && liveA.gear() == beforeGear
          && liveA.engineState().rpm() == beforeEngine.rpm()
          && liveA.engineState().angle == beforeEngine.angle
          && liveA.drivelineOutput().clutchTorque == beforeOutput.clutchTorque
          && !afterToggleTelemetry.assistTractionControl
          && !afterToggleTelemetry.assistAntiLockBrakes
          && !afterToggleTelemetry.assistStability
          && !afterToggleTelemetry.assistSteeringYawRate
          && !afterToggleTelemetry.assistAutoHold
          && !afterToggleTelemetry.assistIdle,
          "runtime assist toggle preserves session state and updates telemetry flags");
    for (int i = 0; i < 120; ++i) {
        liveA.advance(drive, 0.005);
        liveB.advance(drive, 0.005);
    }
    // Toggle three systems back on at another mid-drive point.
    for (const auto assist : {DriveAssist::tractionControl, DriveAssist::antiLockBrakes,
                              DriveAssist::stabilityAssist}) {
        setDriveAssistEnabled(liveSettings, assist, true);
        liveA.setAssistEnabled(assist, true);
        liveB.setAssistEnabled(assist, true);
    }
    for (int i = 71; i >= 0; --i) {
        if (i == 35) {
            liveA.setAssists(DriveAssistSettings{});
            liveB.setAssists(DriveAssistSettings{});
        }
        liveA.advance(drive, 0.005);
        liveB.advance(drive, 0.005);
    }
    const auto finalA = liveA.telemetry();
    const auto finalB = liveB.telemetry();
    check(liveA.time() == liveB.time() && liveA.time() > beforeTime + 0.9
          && liveA.vehicleState().x == liveB.vehicleState().x
          && liveA.vehicleState().y == liveB.vehicleState().y
          && liveA.vehicleState().yaw == liveB.vehicleState().yaw
          && finalA.rpm == finalB.rpm && finalA.gear == finalB.gear
          && finalA.steeringAngle == finalB.steeringAngle
          && finalA.steeringTrim == finalB.steeringTrim
          && finalA.yawRateTarget == finalB.yawRateTarget
          && finalA.wheelDriveTorque == finalB.wheelDriveTorque
          && finalA.assistTractionControl && finalA.assistAntiLockBrakes
          && finalA.assistStability && finalA.assistSteeringYawRate
          && finalA.assistAutoHold && finalA.assistIdle
          && liveA.engine().profile().retries == 0,
          "runtime assist toggle schedules are bit-identical across repeated sessions");
}

void keyboardInputErgonomics() {
    constexpr double twoPi = 6.283185307179586476925286766559;
    bool invalidConfig = false;
    try {
        KeyboardInputConfig bad;
        bad.steeringBuildTime = 0.0;
        KeyboardInputFilter rejected(bad);
    } catch (const std::invalid_argument&) { invalidConfig = true; }
    check(invalidConfig, "invalid keyboard input timing configuration rejected");

    const KeyboardInputConfig defaults;
    check(defaults.steeringBuildTime > 0.0 && defaults.steeringReturnTime > 0.0
          && defaults.steeringOppositeLockTime > 0.0
          && defaults.steeringOppositeLockTime < defaults.steeringBuildTime
          && defaults.steeringBuildTime < 0.25 && defaults.steeringReturnTime < 0.2
          && defaults.throttleRiseTime > defaults.brakeRiseTime
          && defaults.throttleFallTime > 0.0 && defaults.brakeFallTime > 0.0,
          "keyboard input defaults are finite and shape digital keys progressively");
    metric("keyboard steering build time s", defaults.steeringBuildTime);
    metric("keyboard steering return time s", defaults.steeringReturnTime);
    metric("keyboard steering opposite-lock time s", defaults.steeringOppositeLockTime);
    metric("keyboard throttle rise/fall time s", defaults.throttleRiseTime);
    metric("keyboard brake rise time s", defaults.brakeRiseTime);

    const double fineDt = 1.0 / 600.0;
    const KeyboardInputRaw neutral{};
    const KeyboardInputRaw left{true, false, false, false};
    const KeyboardInputRaw right{false, true, false, false};
    const KeyboardInputRaw both{true, true, false, false};
    const KeyboardInputRaw gas{false, false, true, false};
    const KeyboardInputRaw stop{false, false, false, true};

    // Steering build: holding a key reaches exactly full request and stays there.
    KeyboardInputFilter filter;
    int buildSteps = 0;
    while (filter.state().steer < 1.0 - 1e-9 && buildSteps < 5000) {
        filter.update(left, fineDt);
        ++buildSteps;
    }
    const double measuredBuild = buildSteps * fineDt;
    metric("keyboard steering measured build time s", measuredBuild);
    check(std::abs(measuredBuild - defaults.steeringBuildTime) <= fineDt + 1e-12,
          "keyboard steering reaches full lock at the configured build time");
    for (int i = 0; i < 20; ++i) filter.update(left, fineDt);
    check(filter.state().steer == 1.0, "keyboard steering holds full lock without overshoot");

    // Steering return: release returns to centre at the return rate.
    int returnSteps = 0;
    while (filter.state().steer > 0.0 && returnSteps < 5000) {
        filter.update(neutral, fineDt);
        ++returnSteps;
    }
    const double measuredReturn = returnSteps * fineDt;
    metric("keyboard steering measured return time s", measuredReturn);
    check(std::abs(measuredReturn - defaults.steeringReturnTime) <= fineDt + 1e-12,
          "keyboard steering returns to centre at the configured time");

    // Zero/invalid dt does not advance state.
    filter.update(left, 0.0);
    filter.update(left, -1.0);
    filter.update(left, std::numeric_limits<double>::quiet_NaN());
    check(filter.state().steer == 0.0 && filter.state().throttle == 0.0
          && filter.state().brake == 0.0,
          "keyboard filter ignores non-positive or non-finite time steps");

    // Both steer keys held cancels input and returns to centre.
    filter.reset();
    for (int i = 0; i < 200; ++i) filter.update(left, fineDt);
    check(filter.state().steer > 0.999, "keyboard steering builds before cancellation");
    int cancelSteps = 0;
    while (filter.state().steer > 0.0 && cancelSteps < 5000) {
        filter.update(both, fineDt);
        ++cancelSteps;
    }
    metric("keyboard steering cancel time s", cancelSteps * fineDt);
    check(std::abs(cancelSteps * fineDt - defaults.steeringReturnTime) <= 2.0 * fineDt + 1e-12,
          "holding both steer keys returns to centre at the return rate");

    // Reversal: opposite key unwinds at the faster opposite-lock rate and then
    // builds toward the new direction at the normal build rate.
    filter.reset();
    for (int i = 0; i < 5000 && filter.state().steer < 1.0 - 1e-9; ++i)
        filter.update(left, fineDt);
    int unwindSteps = 0;
    while (filter.state().steer > 0.0 && unwindSteps < 5000) {
        filter.update(right, fineDt);
        ++unwindSteps;
    }
    const double measuredUnwind = unwindSteps * fineDt;
    metric("keyboard steering opposite-lock unwind s", measuredUnwind);
    check(std::abs(measuredUnwind - defaults.steeringOppositeLockTime) <= fineDt + 1e-12,
          "keyboard reversal unwinds at the opposite-lock rate");
    int reversalSteps = unwindSteps;
    while (filter.state().steer > -1.0 + 1e-9 && reversalSteps < 5000) {
        filter.update(right, fineDt);
        ++reversalSteps;
    }
    const double measuredReversal = reversalSteps * fineDt;
    metric("keyboard steering full left-to-right reversal s", measuredReversal);
    check(std::abs(measuredReversal - (defaults.steeringOppositeLockTime
                                       + defaults.steeringBuildTime)) <= 2.0 * fineDt + 1e-12,
          "keyboard direction reversal uses opposite-lock plus build time");
    check(measuredReversal < 2.0 * 0.14,
          "keyboard direction reversal is faster than the legacy full-scale reversal");

    // Fixed 60 Hz frame sequence: tap, hold, return, reversal and slalom/lane
    // change-like inputs stay bounded, deterministic and smooth.
    const double dt60 = 1.0 / 60.0;
    KeyboardInputFilter tapFilter;
    double tapPeak = 0.0;
    for (int i = 0; i < 3; ++i) tapPeak = tapFilter.update(left, dt60).steer;
    metric("keyboard 50 ms steering tap peak", tapPeak);
    check(std::abs(tapPeak - 0.3125) < 1e-12
          && tapPeak < 3.0 * dt60 / 0.14,
          "keyboard short tap produces a proportional reduced correction");
    int tapReturnFrames = 0;
    while (tapFilter.state().steer > 0.0 && tapReturnFrames < 100) {
        tapFilter.update(neutral, dt60);
        ++tapReturnFrames;
    }
    check(tapReturnFrames == 3, "keyboard tap returns cleanly to zero");

    struct Segment { double duration; KeyboardInputRaw raw; };
    const Segment slalom[] = {
        {0.20, left},
        {0.12, neutral},
        {0.20, right},
        {0.10, left},
        {0.20, neutral},
        {0.25, right},
        {0.30, neutral},
    };
    KeyboardInputFilter slalomA, slalomB;
    double slalomMaxDelta = 0.0, slalomMin = 0.0, slalomMax = 0.0;
    bool slalomFinite = true, slalomDeterministic = true;
    for (const auto& segment : slalom) {
        const int frames = static_cast<int>(std::llround(segment.duration / dt60));
        for (int frame = 0; frame < frames; ++frame) {
            const double previous = slalomA.state().steer;
            const auto a = slalomA.update(segment.raw, dt60);
            const auto b = slalomB.update(segment.raw, dt60);
            if (a.steer != b.steer) slalomDeterministic = false;
            if (!std::isfinite(a.steer)) slalomFinite = false;
            slalomMin = std::min(slalomMin, a.steer);
            slalomMax = std::max(slalomMax, a.steer);
            slalomMaxDelta = std::max(slalomMaxDelta, std::abs(a.steer - previous));
        }
    }
    metric("keyboard slalom max steering delta per 60 Hz frame", slalomMaxDelta);
    check(slalomFinite && slalomDeterministic && slalomMin >= -1.0 && slalomMax <= 1.0
          && slalomMax > 0.99 && slalomMin < -0.99
          && slalomMaxDelta <= dt60 / defaults.steeringOppositeLockTime + 1e-9
          && std::abs(slalomA.state().steer) < 1e-12,
          "keyboard slalom/lane-change sequence is bounded, smooth, deterministic and settles");

    // Progressive throttle/brake ramps with reliable full-scale holds.
    KeyboardInputFilter pedals;
    int throttleSteps = 0;
    while (pedals.state().throttle < 1.0 - 1e-9 && throttleSteps < 5000) {
        pedals.update(gas, fineDt);
        ++throttleSteps;
    }
    metric("keyboard throttle rise time s", throttleSteps * fineDt);
    check(std::abs(throttleSteps * fineDt - defaults.throttleRiseTime) <= fineDt + 1e-12,
          "keyboard throttle ramps to full scale at the configured rise time");
    for (int i = 0; i < 20; ++i) pedals.update(gas, fineDt);
    check(pedals.state().throttle == 1.0, "keyboard full throttle holds at one");
    int throttleFallSteps = 0;
    while (pedals.state().throttle > 0.0 && throttleFallSteps < 5000) {
        pedals.update(neutral, fineDt);
        ++throttleFallSteps;
    }
    metric("keyboard throttle fall time s", throttleFallSteps * fineDt);
    check(std::abs(throttleFallSteps * fineDt - defaults.throttleFallTime) <= fineDt + 1e-12,
          "keyboard throttle releases at the configured fall time");

    KeyboardInputFilter brake; // no pedal pressed
    int brakeSteps = 0;
    while (brake.state().brake < 1.0 - 1e-9 && brakeSteps < 5000) {
        brake.update(stop, fineDt);
        ++brakeSteps;
    }
    metric("keyboard brake rise time s", brakeSteps * fineDt);
    check(std::abs(brakeSteps * fineDt - defaults.brakeRiseTime) <= fineDt + 1e-12,
          "keyboard brake ramps to full scale at the configured rise time");
    for (int i = 0; i < 20; ++i) brake.update(stop, fineDt);
    check(brake.state().brake == 1.0, "keyboard full braking holds at one");
    int brakeFallSteps = 0;
    while (brake.state().brake > 0.0 && brakeFallSteps < 5000) {
        brake.update(neutral, fineDt);
        ++brakeFallSteps;
    }
    metric("keyboard brake fall time s", brakeFallSteps * fineDt);
    check(std::abs(brakeFallSteps * fineDt - defaults.brakeFallTime) <= fineDt + 1e-12,
          "keyboard brake releases at the configured fall time");

    KeyboardInputFilter tapGas;
    double gasTapPeak = 0.0;
    for (int i = 0; i < 3; ++i) gasTapPeak = tapGas.update(gas, dt60).throttle;
    check(std::abs(gasTapPeak - 3.0 * dt60 / defaults.throttleRiseTime) < 1e-12
          && gasTapPeak < 0.25,
          "keyboard throttle tap produces a small proportional input");
    for (int i = 0; i < 3; ++i) tapGas.update(neutral, dt60);
    check(tapGas.state().throttle == 0.0, "keyboard throttle tap decays cleanly");

    KeyboardInputFilter independent;
    for (int i = 0; i < 180; ++i) independent.update({false, false, true, true}, fineDt);
    check(independent.state().throttle == 1.0 && independent.state().brake == 1.0,
          "keyboard throttle and brake build independently");
    for (int i = 0; i < 110; ++i) independent.update(gas, fineDt);
    check(independent.state().brake == 0.0 && independent.state().throttle == 1.0,
          "releasing brake leaves keyboard throttle unchanged");
}

void keyboardShiftGateTest() {
    constexpr double twoPi = 6.283185307179586476925286766559;
    const DrivelineConfig driveline;
    const double radius = TireConfig{}.radius;
    const double limitRpm = 8250.0;
    auto speedForRpm = [&](int gear, double rpm) {
        return rpm * twoPi / 60.0 * radius / std::abs(driveline.totalRatio(gear));
    };
    const double safeSpeed = speedForRpm(2, limitRpm * 0.95);
    const double overRevSpeed = speedForRpm(2, limitRpm * 1.05);
    metric("keyboard gate gear-2 safe speed m/s", safeSpeed);
    metric("keyboard gate gear-2 over-rev speed m/s", overRevSpeed);
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 3, false, overRevSpeed)
              == ShiftGateResult::overRev,
          "keyboard shift gate rejects an obvious over-rev downshift");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 3, false, safeSpeed)
              == ShiftGateResult::allowed,
          "keyboard shift gate allows a safe downshift");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 3, true, overRevSpeed)
              == ShiftGateResult::allowed,
          "keyboard shift gate allows upshifts at high speed");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 6, true, 10.0)
              == ShiftGateResult::invalidGear,
          "keyboard shift gate rejects upshift beyond top gear");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, -1, false, 0.0)
              == ShiftGateResult::invalidGear,
          "keyboard shift gate rejects downshift below reverse");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, -1, true, 0.0)
              == ShiftGateResult::allowed,
          "keyboard shift gate allows upshift out of reverse");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 0, false, 5.0)
              == ShiftGateResult::reverseTooFast,
          "keyboard shift gate rejects reverse engagement while moving forward");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 0, false, 1.0)
              == ShiftGateResult::allowed,
          "keyboard shift gate allows reverse near standstill");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 1, false, 5.0)
              == ShiftGateResult::allowed,
          "keyboard shift gate allows 1st-to-neutral at speed");
    check(evaluateKeyboardShiftGate(driveline, radius, limitRpm, 1, false, 1.0)
              == ShiftGateResult::allowed,
          "keyboard shift gate allows 1st-to-reverse near standstill");
    check(evaluateKeyboardShiftGate(driveline, 0.0, limitRpm, 3, false, 100.0)
              == ShiftGateResult::allowed,
          "keyboard shift gate degrades safely with missing geometry");
    check(shiftGateResultId(ShiftGateResult::overRev) == "over_rev"
          && shiftGateResultId(ShiftGateResult::allowed) == "allowed",
          "keyboard shift gate exposes stable reason ids");
}

void keyboardDriveIntegration(const EngineConfig& cfg) {
    constexpr double dt = 1.0 / 60.0;
    DriveOptions options;
    options.gearbox = GearboxType::dct;
    options.threads = defaultWorkerCount();
    DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
    KeyboardInputFilter filter;
    auto drive = [&](const KeyboardInputRaw& raw) {
        const auto keys = filter.update(raw, dt);
        DriverInput input;
        input.throttle = keys.throttle;
        input.brake = keys.brake;
        input.steer = keys.steer;
        session.advance(input, dt);
    };

    const KeyboardInputRaw gas{false, false, true, false};
    const KeyboardInputRaw brake{false, false, false, true};
    const KeyboardInputRaw gasLeft{true, false, true, false};
    const KeyboardInputRaw gasRight{false, true, true, false};

    for (int i = 0; i < 36; ++i) session.advance(DriverInput{}, dt);
    check(session.telemetry().engineRunning, "keyboard DCT session starts and idles");

    double earlyThrottle = 0.0;
    for (int i = 0; i < 60; ++i) {
        const auto keys = filter.update(gas, dt);
        if (i == 2) earlyThrottle = keys.throttle;
        DriverInput input;
        input.throttle = keys.throttle;
        session.advance(input, dt);
    }
    const auto launched = session.telemetry();
    metric("keyboard DCT launch 1 s speed km/h", launched.speedKmh);
    metric("keyboard throttle after 50 ms", earlyThrottle);
    check(earlyThrottle > 0.1 && earlyThrottle < 0.4,
          "keyboard throttle ramps progressively from zero");
    check(filter.state().throttle == 1.0 && launched.throttle > 0.99,
          "keyboard full throttle reaches and holds full demand");
    check(launched.speedKmh > 12.0 && !launched.offTrack,
          "progressive keyboard throttle launches the DCT car cleanly");

    const double yawBeforeLeft = session.vehicleState().yaw;
    for (int i = 0; i < 30; ++i) drive(gasLeft);
    const auto leftTelemetry = session.telemetry();
    metric("keyboard steady left steer yaw change rad",
           session.vehicleState().yaw - yawBeforeLeft);
    metric("keyboard steady left steer wheel angle deg", leftTelemetry.steeringAngle / degrees);
    check(std::abs(filter.state().steer - 1.0) < 1e-12
          && leftTelemetry.steeringAngle > 0.0
          && session.vehicleState().yaw > yawBeforeLeft + 0.02,
          "keyboard steady left steer turns the car smoothly");

    for (int i = 0; i < 30; ++i) drive(gasRight);
    const auto rightTelemetry = session.telemetry();
    metric("keyboard reversal right wheel angle deg", rightTelemetry.steeringAngle / degrees);
    check(filter.state().steer == -1.0 && rightTelemetry.steeringAngle < 0.0
          && std::isfinite(rightTelemetry.lateralAcceleration),
          "keyboard direction reversal produces the opposite steering request");

    double partialBrake = 0.0;
    int fullBrakeFrame = -1;
    for (int i = 0; i < 90; ++i) {
        const auto keys = filter.update(brake, dt);
        if (i == 2) partialBrake = keys.brake;
        if (fullBrakeFrame < 0 && keys.brake == 1.0) fullBrakeFrame = i;
        DriverInput input;
        input.brake = keys.brake;
        session.advance(input, dt);
    }
    const auto braked = session.telemetry();
    metric("keyboard brake after 50 ms", partialBrake);
    metric("keyboard full brake frame", fullBrakeFrame);
    metric("keyboard braked speed km/h", braked.speedKmh);
    check(partialBrake > 0.1 && partialBrake < 0.7,
          "keyboard brake ramps progressively from zero");
    check(fullBrakeFrame >= 0 && fullBrakeFrame <= 8 && filter.state().brake == 1.0,
          "keyboard brake reaches full demand within 0.12 s and holds it");
    check(braked.speedKmh < 1.0 && braked.autoHolding,
          "keyboard full braking stops the car and engages auto-hold");
    check(session.engine().profile().retries == 0,
          "keyboard DCT integration remains numerically stable");
}

void keyboardManualLaunchTest(const EngineConfig& cfg) {
    constexpr double dt = 1.0 / 60.0;
    DriveOptions options;
    options.gearbox = GearboxType::manual;
    options.threads = defaultWorkerCount();
    DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
    KeyboardInputFilter filter;

    DriverInput pedalDown;
    pedalDown.clutch = 0.0;
    for (int i = 0; i < 36; ++i) session.advance(pedalDown, dt);
    check(session.telemetry().engineRunning && session.telemetry().clutch < 0.05,
          "keyboard manual clutch-held start idles disengaged");

    const KeyboardInputRaw gas{false, false, true, false};
    for (int i = 0; i < 72; ++i) {
        const auto keys = filter.update(gas, dt);
        DriverInput input;
        input.throttle = keys.throttle;
        input.clutch = 1.0;
        session.advance(input, dt);
    }
    const auto launched = session.telemetry();
    metric("keyboard manual launch speed km/h", launched.speedKmh);
    metric("keyboard manual launch RPM", launched.rpm);
    check(launched.gear == 1 && launched.speedKmh > 12.0 && launched.clutch > 0.85
          && !launched.stalled && launched.rpm > 600.0,
          "progressive keyboard throttle and clutch release launch the manual car");

    const auto gate = evaluateKeyboardShiftGate(
        DrivelineConfig{}, TireConfig{}.radius, cfg.limitRpm, session.gear(), true,
        session.telemetry().speed);
    check(gate == ShiftGateResult::allowed, "manual upshift request passes the keyboard gate");

    DriverInput clutchedShift;
    clutchedShift.clutch = 0.0;
    clutchedShift.shiftUp = true;
    session.advance(clutchedShift, dt);
    check(session.targetGear() == 2 && session.shifting(),
          "Shift+E requests a manual upshift with keyboard clutch held");
    clutchedShift.shiftUp = false;
    for (int i = 0; i < 12; ++i) session.advance(clutchedShift, dt);
    check(session.gear() == 2 && !session.shifting(),
          "manual keyboard upshift engages after the shift timer");
    check(session.engine().profile().retries == 0,
          "keyboard manual launch/shift integration is numerically stable");
}

void shiftSchedule(const std::filesystem::path& configDir) {
    constexpr double dt = 0.005;
    const GearboxType gearboxes[] = {GearboxType::automatic, GearboxType::dct};
    DriveOptions sport;
    DriveOptions comfort;
    comfort.sportShift = false;
    std::vector<EngineConfig> configs;
    for (const auto& preset : enginePresets)
        configs.push_back(loadConfig(configDir / (std::string(preset.id) + ".json")));

    // Dyno-cache-backed calibration: each preset's optional sport WOT upshift
    // metadata must match the tractive-force equality point derived from its
    // cached full-load curve and the shared driveline ratios.
    std::ifstream cacheInput(configDir / "dyno-curves.csv", std::ios::binary);
    check(static_cast<bool>(cacheInput), "dyno curve cache exists for shift calibration");
    std::ostringstream cacheStream;
    cacheStream << cacheInput.rdbuf();
    const std::string cacheText = cacheStream.str();
    const DrivelineConfig defaultDriveline;
    for (std::size_t p = 0; p < enginePresets.size(); ++p) {
        const auto& cfg = configs[p];
        const auto& preset = enginePresets[p];
        DynoCurve cachedCurve;
        check(parseDynoCurveCache(cacheText, preset.id, cfg, cachedCurve),
              "shift calibration dyno cache fingerprint matches preset");
        const double derivedOptimum = optimalWotUpshiftRpm(cachedCurve, defaultDriveline);
        metric((std::string(preset.id) + " derived WOT upshift RPM").c_str(), derivedOptimum);
        metric((std::string(preset.id) + " calibrated WOT upshift RPM").c_str(), cfg.sportWotUpshiftRpm);
        check(cfg.sportWotUpshiftRpm > 0.0 && cfg.sportShiftRiseRpmPerSecond > 0.0,
              "preset provides complete sport shift calibration metadata");
        check(std::abs(derivedOptimum - cfg.sportWotUpshiftRpm) < 1.5,
              "preset WOT upshift calibration matches dyno curve force equality");
        auto stripped = cfg;
        stripped.sportWotUpshiftRpm = 0.0;
        stripped.sportShiftRiseRpmPerSecond = 0.0;
        check(dynoConfigFingerprint(stripped) == dynoConfigFingerprint(cfg)
              && configJson(cfg).find("sport_wot_upshift_rpm") != std::string::npos
              && configJson(stripped).find("sport_wot_upshift_rpm") == std::string::npos,
              "shift calibration metadata round-trips without changing dyno cache fingerprint");
        const auto roundTrip = parseConfig(configJson(cfg));
        check(roundTrip.sportWotUpshiftRpm == cfg.sportWotUpshiftRpm
              && roundTrip.sportShiftRiseRpmPerSecond == cfg.sportShiftRiseRpmPerSecond,
              "engine configuration round-trips shift calibration metadata");
    }
    bool partialMetadataRejected = false;
    try { (void)parseConfig("{\"sport_wot_upshift_rpm\": 7000}"); }
    catch (const std::invalid_argument&) { partialMetadataRejected = true; }
    bool outOfRangeMetadataRejected = false;
    try {
        (void)parseConfig("{\"idle_rpm\": 850, \"limit_rpm\": 7000, \"sport_wot_upshift_rpm\": 7500, "
                          "\"sport_shift_rise_rpm_per_s\": 4000}");
    } catch (const std::invalid_argument&) { outOfRangeMetadataRejected = true; }
    check(partialMetadataRejected && outOfRangeMetadataRejected,
          "invalid sport shift calibration metadata is rejected");

    // Schedule shape and limiter margins for every engine preset and both
    // automatic and DCT profiles.
    for (std::size_t p = 0; p < enginePresets.size(); ++p) {
        const auto& cfg = configs[p];
        const auto& preset = enginePresets[p];
        for (const auto gearbox : gearboxes) {
            const std::string prefix = std::string(preset.id) + "/" + std::string(gearboxId(gearbox));
            const double shiftTime = gearbox == GearboxType::dct ? 0.035 : 0.08;
            const double zero = automaticUpshiftThresholdRpm(cfg, gearbox, sport, 0.0);
            const double light = automaticUpshiftThresholdRpm(cfg, gearbox, sport, 0.15);
            const double low = automaticUpshiftThresholdRpm(cfg, gearbox, sport, 0.35);
            const double mid = automaticUpshiftThresholdRpm(cfg, gearbox, sport, 0.50);
            const double full = automaticUpshiftThresholdRpm(cfg, gearbox, sport, 1.0);
            const double ceiling = sportLimiterCeilingRpm(cfg, gearbox, sport);
            const double expectedCeiling = cfg.limitRpm
                - (0.0125 * cfg.limitRpm + cfg.sportShiftRiseRpmPerSecond * shiftTime);
            const double expectedLight = std::max(cfg.idleRpm * 2.0, 0.30 * cfg.sportWotUpshiftRpm);
            metric((prefix + " upshift light throttle RPM").c_str(), light);
            metric((prefix + " upshift mid throttle RPM").c_str(), mid);
            metric((prefix + " upshift full throttle RPM").c_str(), full);
            check(std::abs(zero - light) < 1e-9 && std::abs(light - expectedLight) < 1e-9
                  && light > 1800.0 && light < 3000.0,
                  "light-throttle sport upshift threshold uses the per-engine light anchor");
            check(std::abs(ceiling - expectedCeiling) < 1e-6
                  && std::abs(full - std::min(cfg.sportWotUpshiftRpm, ceiling)) < 1e-9
                  && std::abs(sportWotUpshiftRequestRpm(cfg, gearbox, sport) - full) < 1e-9,
                  "full-throttle request derives from calibration, override and shift-time limiter margin");
            check(full <= cfg.limitRpm * 0.975 + 1e-9,
                  "full-throttle upshift threshold is safely below the configured limiter");
            const double expectedMid = light + (full - light) * ((0.50 - 0.15) / 0.85);
            check(std::abs(mid - expectedMid) < 1e-9 && low > light && low < mid && mid < full,
                  "partial-throttle sport schedule is a smooth monotonic ramp");
            bool monotonic = true;
            double previous = 0.0;
            for (int i = 0; i <= 100; ++i) {
                const double value = automaticUpshiftThresholdRpm(cfg, gearbox, sport, i / 100.0);
                if (value + 1e-9 < previous) monotonic = false;
                monotonic = monotonic && value < cfg.limitRpm;
                previous = value;
            }
            check(monotonic, "upshift threshold is monotonic and below the limiter");
            const double downshift = sportDownshiftThresholdRpm(cfg, sport);
            const double kickdown = sportKickdownThresholdRpm(cfg, sport);
            const double targetUpper = sportDownshiftTargetUpperRpm(cfg, gearbox, sport, 0.0);
            const double kickdownUpper = sportDownshiftTargetUpperRpm(cfg, gearbox, sport, 1.0);
            check(std::abs(downshift - std::max(cfg.idleRpm * 1.5, 0.50 * cfg.sportWotUpshiftRpm)) < 1e-6
                  && downshift > 3200.0 && downshift < full
                  && kickdown > downshift && kickdown < full,
                  "sport downshift and kickdown thresholds scale with the engine optimum");
            check(targetUpper <= std::min(0.88 * cfg.sportWotUpshiftRpm, ceiling) + 1e-6
                  && targetUpper < cfg.limitRpm * 0.985,
                  "downshift target ceiling stays in the sporty band and clear of the limiter");
            check(kickdownUpper <= 0.90 * full + 1e-6 && kickdownUpper <= targetUpper + 1e-6,
                  "kickdown target bound preserves hysteresis below the upshift threshold");
            const double comfortRpm = automaticUpshiftThresholdRpm(cfg, gearbox, comfort, 1.0);
            const double comfortLight = automaticUpshiftThresholdRpm(cfg, gearbox, comfort, 0.15);
            check(std::abs(comfortRpm - 6200.0) < 1e-9 && std::abs(comfortLight - 6200.0) < 1e-9
                  && comfortRpm <= cfg.limitRpm * 0.92 + 1e-9 && comfortRpm < cfg.limitRpm - 300.0,
                  "comfort schedule keeps the previous 6200 RPM target and limiter-safe ceiling");
        }
        const double automaticFull = automaticUpshiftThresholdRpm(
            cfg, GearboxType::automatic, sport, 1.0);
        const double dctFull = automaticUpshiftThresholdRpm(cfg, GearboxType::dct, sport, 1.0);
        check(dctFull >= automaticFull - 1e-9,
              "shorter DCT shift allows at least the automatic upshift threshold");
        if (cfg.sportWotUpshiftRpm >= cfg.limitRpm - 1e-9) {
            check(automaticFull > 7400.0 && dctFull > 7400.0,
                  "limiter-peak engines raise full-throttle upshift above the former flat 7400 RPM cap");
        } else {
            check(std::abs(automaticFull - cfg.sportWotUpshiftRpm) < 1e-9
                  && std::abs(dctFull - cfg.sportWotUpshiftRpm) < 1e-9
                  && automaticFull < cfg.limitRpm - 300.0,
                  "lower-revving engine shifts at its derived tractive-force optimum below the limiter");
        }
    }

    // Custom engine configurations without calibration metadata fall back to a
    // conservative limiter-capped schedule derived from configured idle/limiter.
    {
        auto custom = configs[0];
        custom.sportWotUpshiftRpm = 0.0;
        custom.sportShiftRiseRpmPerSecond = 0.0;
        for (const auto gearbox : gearboxes) {
            const double shiftTime = gearbox == GearboxType::dct ? 0.035 : 0.08;
            const double full = automaticUpshiftThresholdRpm(custom, gearbox, sport, 1.0);
            const double light = automaticUpshiftThresholdRpm(custom, gearbox, sport, 0.0);
            const double expectedCeiling = custom.limitRpm
                - (0.05 * custom.limitRpm + 2500.0 * shiftTime);
            check(std::abs(full - expectedCeiling) < 1e-6 && light < full
                  && full < custom.limitRpm - 300.0,
                  "uncalibrated custom engine uses limiter-capped fallback schedule");
            bool monotonic = true;
            double previous = 0.0;
            for (int i = 0; i <= 100; ++i) {
                const double value = automaticUpshiftThresholdRpm(custom, gearbox, sport, i / 100.0);
                if (value + 1e-9 < previous) monotonic = false;
                previous = value;
            }
            check(monotonic, "fallback sport schedule is monotonic");
        }
        DriveOptions overrideOptions;
        overrideOptions.sportUpshiftRpm = 6000.0;
        overrideOptions.sportDownshiftRpm = 2800.0;
        check(std::abs(sportDownshiftThresholdRpm(custom, overrideOptions) - 2800.0) < 1e-9
              && std::abs(sportWotUpshiftRequestRpm(custom, GearboxType::dct, overrideOptions) - 6000.0) < 1e-9,
              "explicit sport shift overrides remain supported");
        bool badOptionsRejected = false;
        try {
            DriveOptions bad;
            bad.sportUpshiftRpm = 5000.0;
            bad.sportDownshiftRpm = 6000.0;
            DriveSession rejected(custom, {}, {}, defaultTrackConfig(), bad);
        } catch (const std::invalid_argument&) { badOptionsRejected = true; }
        check(badOptionsRejected, "invalid sport shift override pair is rejected");
    }

    // Full-throttle launch integration: every engine preset under automatic and
    // DCT requests an upshift, engages the next gear below the limiter and does
    // not sit on the limiter during the shift/rev-cut transient.
    for (std::size_t p = 0; p < enginePresets.size(); ++p) {
        const auto& cfg = configs[p];
        const auto& preset = enginePresets[p];
        for (const auto gearbox : gearboxes) {
            DriveOptions options;
            options.gearbox = gearbox;
            options.threads = 4;
            DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
            const double threshold = automaticUpshiftThresholdRpm(cfg, gearbox, options, 1.0);
            const double shiftTime = gearbox == GearboxType::dct ? 0.035 : 0.08;
            DriverInput launch;
            launch.throttle = 1.0;
            double requestRpm = 0.0, engagedRpm = 0.0, peakRpm = 0.0, engageTime = -1.0;
            bool requested = false, engaged = false, limiterSeen = false;
            for (int i = 0; i < 2400; ++i) {
                session.advance(launch, dt);
                const auto telemetry = session.telemetry();
                limiterSeen = limiterSeen || session.engineState().limiter;
                if (!requested && telemetry.targetGear > 1) {
                    requested = true;
                    requestRpm = telemetry.rpm;
                }
                if (requested) {
                    peakRpm = std::max(peakRpm, telemetry.rpm);
                    if (!engaged && telemetry.gear > 1) {
                        engaged = true;
                        engagedRpm = telemetry.rpm;
                        engageTime = telemetry.time;
                    }
                    if (engaged && telemetry.time >= engageTime + 0.30) break;
                }
            }
            const std::string prefix = std::string(preset.id) + "/" + std::string(gearboxId(gearbox));
            metric((prefix + " upshift request RPM").c_str(), requestRpm);
            metric((prefix + " upshift engaged RPM").c_str(), engagedRpm);
            metric((prefix + " upshift peak RPM").c_str(), peakRpm);
            check(requested && engaged && session.gear() > 1,
                  "full-throttle launch upshifts for every engine preset");
            check(requestRpm >= threshold - 100.0 && requestRpm <= threshold + 200.0,
                  "full-throttle upshift requests at the calibrated threshold");
            check(engagedRpm < cfg.limitRpm && peakRpm < cfg.limitRpm
                  && cfg.limitRpm - peakRpm > 0.01 * cfg.limitRpm && !limiterSeen,
                  "full-throttle upshift stays clear of the configured limiter");
            check(peakRpm <= threshold + cfg.sportShiftRiseRpmPerSecond * shiftTime + 40.0,
                  "full-throttle shift transient stays within the calibrated rise allowance");
            check(session.engine().profile().retries == 0,
                  "full-throttle upshift launch engine stability");
        }
    }

    // Comfort schedule launch integration: the legacy 6200 RPM full-throttle
    // target still shifts safely under automatic control.
    {
        const auto& cfg = configs[0];
        DriveOptions comfortLaunch;
        comfortLaunch.gearbox = GearboxType::automatic;
        comfortLaunch.sportShift = false;
        comfortLaunch.threads = 4;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), comfortLaunch);
        DriverInput launch;
        launch.throttle = 1.0;
        bool requested = false, limiterSeen = false;
        double requestRpm = 0.0;
        for (int i = 0; i < 2400; ++i) {
            session.advance(launch, dt);
            limiterSeen = limiterSeen || session.engineState().limiter;
            const auto telemetry = session.telemetry();
            if (!requested && telemetry.targetGear > 1) {
                requested = true;
                requestRpm = telemetry.rpm;
                break;
            }
        }
        metric("comfort V8 upshift request RPM", requestRpm);
        check(requested && std::abs(requestRpm - 6200.0) < 150.0 && !limiterSeen
              && session.engine().profile().retries == 0,
              "comfort schedule upshifts near 6200 RPM without limiter activity");
    }

    // Sport braking downshift integration: accelerate a V8 automatic on the
    // drag strip, brake, and verify a multi-gear downshift keeps predicted
    // engine speed in the sport band below the limiter without upshift hunting.
    {
        const auto& cfg = configs[0];
        const auto drag = loadDrivePreset(configDir / "r8-drag.json");
        DriveOptions options;
        options.gearbox = GearboxType::automatic;
        options.threads = 4;
        DriveSession session(cfg, drag.driveline, drag.vehicle, drag.track, options);
        DriverInput launch;
        launch.throttle = 1.0;
        int preBrakeGear = 1;
        for (int i = 0; i < 1400; ++i) {
            session.advance(launch, dt);
            preBrakeGear = session.gear();
        }
        const double speedAtBrake = session.telemetry().speedKmh;
        DriverInput braking;
        braking.brake = 1.0;
        bool downshifted = false, overRev = false, limiterSeen = false, upshiftDuringBrake = false;
        int lastGear = session.gear();
        for (int i = 0; i < 500; ++i) {
            session.advance(braking, dt);
            const auto telemetry = session.telemetry();
            limiterSeen = limiterSeen || session.engineState().limiter;
            if (telemetry.gear < lastGear) {
                downshifted = true;
                const int target = telemetry.targetGear > 0 ? telemetry.targetGear : telemetry.gear;
                const double ratio = std::abs(session.driveline().config().totalRatio(target));
                const double predictedRpm = telemetry.speed / session.vehicle().config().tire.radius
                                          * ratio * 60.0 / (2.0 * pi);
                if (predictedRpm > cfg.limitRpm - 0.10 * cfg.limitRpm) overRev = true;
            }
            if (telemetry.gear > lastGear) upshiftDuringBrake = true;
            lastGear = telemetry.gear;
            if (telemetry.rpm > cfg.limitRpm - 0.01 * cfg.limitRpm) overRev = true;
        }
        metric("sport braking downshift start speed km/h", speedAtBrake);
        metric("sport braking downshift final gear", static_cast<double>(session.gear()));
        check(preBrakeGear >= 3 && downshifted && session.gear() < preBrakeGear,
              "sport braking downshifts from high gear without over-revving");
        check(!overRev && !limiterSeen && !upshiftDuringBrake
              && session.engine().profile().retries == 0,
              "sport braking downshift stays below the limiter without hunting");
    }
}

struct IdleWindowStats {
    double peak{}, minAfter2{}, lastMean{}, smoothPeakToPeak{}, halfDrift{};
};

IdleWindowStats idleWindowStats(const std::vector<double>& times, const std::vector<double>& rpm,
                                double endTime, double sampleDt) {
    IdleWindowStats stats;
    stats.minAfter2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < times.size(); ++i) {
        if (times[i] > endTime + 1e-6) continue;
        stats.peak = std::max(stats.peak, rpm[i]);
        if (times[i] >= 2.0) stats.minAfter2 = std::min(stats.minAfter2, rpm[i]);
    }
    check(std::isfinite(stats.minAfter2), "idle analysis has post-start samples");
    std::vector<double> window;
    for (std::size_t i = 0; i < times.size(); ++i)
        if (times[i] >= endTime - 2.0 - 1e-9 && times[i] <= endTime + 1e-6)
            window.push_back(rpm[i]);
    check(!window.empty(), "idle analysis window has samples");
    stats.lastMean = std::accumulate(window.begin(), window.end(), 0.0) / double(window.size());
    const int smoothCount = std::max(1, static_cast<int>(std::round(0.1 / sampleDt)));
    check(window.size() >= static_cast<std::size_t>(smoothCount), "idle analysis window covers smoothing span");
    double smoothMin = 1e9, smoothMax = -1e9;
    for (std::size_t i = static_cast<std::size_t>(smoothCount) - 1; i < window.size(); ++i) {
        const std::size_t first = i - static_cast<std::size_t>(smoothCount) + 1;
        double sum = 0.0;
        for (std::size_t j = first; j <= i; ++j) sum += window[j];
        const double average = sum / double(smoothCount);
        smoothMin = std::min(smoothMin, average);
        smoothMax = std::max(smoothMax, average);
    }
    stats.smoothPeakToPeak = smoothMax - smoothMin;
    const std::size_t half = window.size() / 2;
    const double firstHalf = std::accumulate(window.begin(), window.begin() + static_cast<std::ptrdiff_t>(half), 0.0)
                             / double(half);
    const double secondHalf = std::accumulate(window.begin() + static_cast<std::ptrdiff_t>(half), window.end(), 0.0)
                              / double(window.size() - half);
    stats.halfDrift = std::abs(firstHalf - secondHalf);
    return stats;
}

void idleGovernorPresets(const std::filesystem::path& configDir) {
    constexpr double dt = 0.005;
    // Drive-mode governor (automatic gearbox, stationary, no input).  The
    // 0.1 s smoothed peak-to-peak and half-window drift separate real hunting
    // from normal cycle-to-cycle combustion ripple.
    for (const auto& preset : enginePresets) {
        const auto cfg = loadConfig(configDir / (std::string(preset.id) + ".json"));
        DriveOptions options;
        options.threads = 4;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
        const double startX = session.vehicleState().x, startY = session.vehicleState().y;
        std::vector<double> times, rpm;
        for (int i = 0; i < 1600; ++i) {
            session.advance(DriverInput{}, dt);
            times.push_back(session.time());
            rpm.push_back(session.engineState().rpm());
        }
        const double target = cfg.idleRpm * 1.08;
        const auto stats = idleWindowStats(times, rpm, 8.0, dt);
        const std::string prefix = std::string(preset.id) + " drive idle ";
        metric((prefix + "mean RPM").c_str(), stats.lastMean);
        metric((prefix + "target RPM").c_str(), target);
        metric((prefix + "0.1s p-p RPM").c_str(), stats.smoothPeakToPeak);
        metric((prefix + "half-drift RPM").c_str(), stats.halfDrift);
        metric((prefix + "peak RPM").c_str(), stats.peak);
        metric((prefix + "min after 2s RPM").c_str(), stats.minAfter2);
        metric((prefix + "position drift m").c_str(),
               std::hypot(session.vehicleState().x - startX, session.vehicleState().y - startY));
        check(session.telemetry().engineRunning && session.telemetry().autoHolding
              && session.telemetry().speed < 1e-3
              && std::hypot(session.vehicleState().x - startX, session.vehicleState().y - startY) < 1e-4,
              "drive idle governor holds stationary car with auto-hold across presets");
        check(std::abs(stats.lastMean - target) <= 0.06 * target,
              "drive idle governor settles near target across engine presets");
        check(stats.smoothPeakToPeak <= 0.06 * target && stats.halfDrift <= 0.03 * target,
              "drive idle governor stable without hunting across engine presets");
        check(stats.minAfter2 >= 0.85 * target && stats.peak < 0.6 * cfg.limitRpm,
              "drive idle governor avoids stall and runaway across engine presets");
        check(session.engine().profile().retries == 0, "drive idle engine integration stability");
    }

    // Free-rev to ~4000 RPM with the clutch held disengaged (manual gearbox)
    // and release.  The engine must return to the governor target without a
    // stall/undershoot, limiter runaway or sticking above idle.  Return takes
    // several seconds because only friction and pumping losses decelerate an
    // unloaded engine.
    for (const auto& preset : enginePresets) {
        const auto cfg = loadConfig(configDir / (std::string(preset.id) + ".json"));
        DriveOptions options;
        options.gearbox = GearboxType::manual;
        options.threads = 4;
        DriveSession session(cfg, {}, {}, defaultTrackConfig(), options);
        DriverInput input;
        input.clutch = 0.0; // clutch pedal pressed/disengaged
        bool released = false;
        double releaseTime = -1.0, peakAfterRelease = 0.0, minLate = 1e9, enterTime = -1.0;
        double maxSpeed = 0.0;
        const double target = cfg.idleRpm * 1.08;
        std::vector<double> times, rpm;
        for (int i = 0; i < 2200; ++i) {
            const double now = session.time();
            const double current = session.engineState().rpm();
            if (released || now < 2.0) {
                input.throttle = 0.0;
            } else {
                input.throttle = 0.15;
                if (current >= 4000.0) {
                    released = true;
                    releaseTime = now;
                    input.throttle = 0.0;
                }
            }
            session.advance(input, dt);
            times.push_back(session.time());
            rpm.push_back(session.engineState().rpm());
            maxSpeed = std::max(maxSpeed, session.telemetry().speed);
            if (released) {
                peakAfterRelease = std::max(peakAfterRelease, session.engineState().rpm());
                if (session.time() > releaseTime + 1.5)
                    minLate = std::min(minLate, session.engineState().rpm());
                if (enterTime < 0.0 && session.time() > releaseTime + 0.2
                    && std::abs(session.engineState().rpm() - target) <= 0.05 * target)
                    enterTime = session.time();
            }
        }
        const auto stats = idleWindowStats(times, rpm, 11.0, dt);
        const std::string prefix = std::string(preset.id) + " rev release ";
        metric((prefix + "time s").c_str(), releaseTime);
        metric((prefix + "enter 5% after s").c_str(), enterTime >= 0.0 ? enterTime - releaseTime : -1.0);
        metric((prefix + "peak after release RPM").c_str(), peakAfterRelease);
        metric((prefix + "min after 1.5s RPM").c_str(), minLate);
        metric((prefix + "final mean RPM").c_str(), stats.lastMean);
        metric((prefix + "target RPM").c_str(), target);
        metric((prefix + "0.1s p-p RPM").c_str(), stats.smoothPeakToPeak);
        check(released && releaseTime > 2.0 && releaseTime < 6.0,
              "free-rev reaches the requested 4000 RPM before release");
        check(enterTime >= 0.0 && enterTime - releaseTime < 7.5 && minLate >= 0.85 * target,
              "rev release returns to idle without stall or undershoot");
        check(peakAfterRelease < 0.65 * cfg.limitRpm && maxSpeed < 0.05,
              "rev release remains bounded and the stationary car is held");
        check(std::abs(stats.lastMean - target) <= 0.06 * target
              && stats.smoothPeakToPeak <= 0.08 * target && stats.halfDrift <= 0.05 * target,
              "rev release settles near idle target without hunting");
        check(session.engine().profile().retries == 0, "rev release engine integration stability");
    }

    // Standalone start scenario path (idleGovernor false, idleRpm target).
    for (const auto& preset : enginePresets) {
        const auto cfg = loadConfig(configDir / (std::string(preset.id) + ".json"));
        Engine engine(cfg);
        engine.setThreadCount(4);
        std::vector<double> times, rpm;
        double nextSample = dt;
        while (engine.state().time < 8.0 - 1e-12) {
            Control control;
            control.ignition = true;
            control.idleGovernor = false;
            control.starter = engine.state().time < 0.9;
            engine.step(control, std::min(1.0 / 30000.0, 8.0 - engine.state().time));
            if (engine.state().time >= nextSample - 1e-12) {
                times.push_back(engine.state().time);
                rpm.push_back(engine.state().rpm());
                while (nextSample <= engine.state().time + 1e-12) nextSample += dt;
            }
        }
        const double target = cfg.idleRpm;
        const auto stats = idleWindowStats(times, rpm, 8.0, dt);
        const std::string prefix = std::string(preset.id) + " start idle ";
        metric((prefix + "mean RPM").c_str(), stats.lastMean);
        metric((prefix + "target RPM").c_str(), target);
        metric((prefix + "0.1s p-p RPM").c_str(), stats.smoothPeakToPeak);
        metric((prefix + "half-drift RPM").c_str(), stats.halfDrift);
        metric((prefix + "peak RPM").c_str(), stats.peak);
        metric((prefix + "min after 2s RPM").c_str(), stats.minAfter2);
        check(std::abs(stats.lastMean - target) <= 0.06 * target,
              "standalone start idle settles near target across engine presets");
        check(stats.smoothPeakToPeak <= 0.06 * target && stats.halfDrift <= 0.03 * target,
              "standalone start idle stable without hunting across engine presets");
        check(stats.minAfter2 >= 0.85 * target && stats.peak < 0.6 * cfg.limitRpm,
              "standalone start idle avoids stall and runaway across engine presets");
        check(engine.profile().retries == 0 && engine.profile().firstOrder == 0,
              "standalone idle integration stability");
    }
}

void drivePresets(const std::filesystem::path& presetFile) {
    const auto defaults = defaultDrivePreset();
    defaults.validate();
    const auto roundTrip = parseDrivePreset(drivePresetJson(defaults));
    check(roundTrip.vehicle.mass == defaults.vehicle.mass
          && roundTrip.vehicle.tire.peakFriction == defaults.vehicle.tire.peakFriction
          && roundTrip.vehicle.antiRollStiffnessRear == defaults.vehicle.antiRollStiffnessRear
          && roundTrip.driveline.layout == defaults.driveline.layout
          && roundTrip.driveline.gearRatios == defaults.driveline.gearRatios
          && roundTrip.track.width == defaults.track.width
          && roundTrip.track.centerline.size() == defaults.track.centerline.size(),
          "drive preset JSON round-trip");
    const auto overridePreset = parseDrivePreset(R"({
        "vehicle": {"mass_kg": 1400.0, "cg_height_m": 0.42},
        "tire": {"peak_friction": 1.22, "load_sensitivity": 0.055},
        "suspension": {"anti_roll_rear_n_m": 15000.0, "spring_rate_front_n_m": 50000.0},
        "driveline": {"layout": "rwd", "front_torque_share": 0.0,
                      "gear_ratios": [3.2, 2.1, 1.55, 1.2, 0.98, 0.82]},
        "track": {"width_m": 13.5, "surface_grip": 0.95, "off_track_grip": 0.5,
                  "barrier_runoff_m": 9.0,
                  "centerline": [[0, 0, 0, 0], [50, 0, 1, 0.02],
                                 [50, 40, 2, 0.05], [0, 40, 1, 0]]}
    })");
    check(overridePreset.vehicle.mass == 1400.0 && overridePreset.vehicle.cgHeight == 0.42
          && overridePreset.vehicle.tire.peakFriction == 1.22
          && overridePreset.vehicle.tire.loadSensitivity == 0.055
          && overridePreset.vehicle.antiRollStiffnessRear == 15000.0
          && overridePreset.vehicle.suspensionStiffnessFront == 50000.0
          && overridePreset.driveline.layout == DriveLayout::rearWheelDrive
          && overridePreset.driveline.gearRatios[0] == 3.2
          && overridePreset.track.width == 13.5
          && overridePreset.track.barrierRunoff == 9.0
          && overridePreset.track.centerline.size() == 4
          && overridePreset.track.centerline[2].z == 2.0
          && overridePreset.track.centerline[2].banking == 0.05,
          "drive preset partial override and explicit centerline");
    check(defaultDrivePreset().track.centerline.size() > 100,
          "omitted preset centerline keeps procedural oval");
    auto throwsInvalid = [](std::string_view document) {
        try { (void)parseDrivePreset(document); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    };
    check(throwsInvalid(R"({"vehicle": {"unknown_key": 1}})"), "preset rejects unknown key");
    check(throwsInvalid(R"({"vehicle": {"mass_kg": "heavy"}})"), "preset rejects wrong type");
    check(throwsInvalid(R"({"vehicle": {"mass_kg": -1}})"), "preset rejects invalid vehicle mass");
    check(throwsInvalid(R"({"driveline": {"layout": "xwd"}})"), "preset rejects invalid layout");
    check(throwsInvalid(R"({"driveline": {"gear_ratios": [1, 2]}})"), "preset rejects wrong gear count");
    check(throwsInvalid(R"({"tire": {"peak_friction": 0}})"), "preset rejects invalid tire");
    check(throwsInvalid(R"({"track": {"centerline": [[0,0],[1,0],[2,0]]}})"),
          "preset rejects degenerate track");
    check(throwsInvalid(R"({"vehicle": )"), "preset rejects malformed JSON");
    check(throwsInvalid(R"({"vehicle": {},})"), "preset rejects trailing comma");
    if (!presetFile.empty()) {
        const auto onDisk = loadDrivePreset(presetFile);
        metric("preset file centerline points", static_cast<double>(onDisk.track.centerline.size()));
        check(onDisk.vehicle.mass == defaults.vehicle.mass
              && onDisk.track.centerline.size() == defaults.track.centerline.size()
              && onDisk.driveline.layout == defaults.driveline.layout,
              "default r8-oval preset loads");
    }
}

void driveLayoutSelection(const EngineConfig& cfg, const std::filesystem::path& configsDir) {
    bool catalog = driveLayoutPresets.size() == 3;
    for (const auto& preset : driveLayoutPresets) {
        DriveLayout parsed = DriveLayout::allWheelDrive;
        catalog = catalog && !preset.id.empty() && !preset.label.empty()
            && driveLayoutId(preset.layout) == preset.id
            && driveLayoutLabel(preset.layout) == preset.label
            && parseDriveLayout(preset.id, parsed) && parsed == preset.layout
            && parseDriveLayout(std::string(preset.label), parsed) && parsed == preset.layout;
    }
    check(catalog, "driveline layout catalog resolves AWD/RWD/FWD");
    DriveLayout parsed = DriveLayout::allWheelDrive;
    check(parseDriveLayout("all-wheel-drive", parsed) && parsed == DriveLayout::allWheelDrive
          && parseDriveLayout("allwheeldrive", parsed) && parsed == DriveLayout::allWheelDrive
          && parseDriveLayout("4WD", parsed) && parsed == DriveLayout::allWheelDrive
          && parseDriveLayout("rear-wheel-drive", parsed) && parsed == DriveLayout::rearWheelDrive
          && parseDriveLayout("frontwheeldrive", parsed) && parsed == DriveLayout::frontWheelDrive,
          "driveline layout aliases resolve case-insensitively");
    check(!parseDriveLayout("xwd", parsed) && !parseDriveLayout("", parsed) && !parseDriveLayout("2wd", parsed),
          "driveline layout rejects unknown names");

    const auto defaults = defaultDrivePreset();
    check(defaults.driveline.layout == DriveLayout::allWheelDrive
          && std::abs(defaults.driveline.frontTorqueShare - 0.40) < 1e-12,
          "default driveline preset remains AWD with 0.40 front share");
    bool jsonRoundTrip = true;
    for (const auto& preset : driveLayoutPresets) {
        DrivePreset document = defaults;
        applyDriveLayout(document, preset.layout);
        const std::string json = drivePresetJson(document);
        jsonRoundTrip = jsonRoundTrip
            && json.find("\"layout\": \"" + std::string(preset.id) + "\"") != std::string::npos;
        const auto roundTrip = parseDrivePreset(json);
        jsonRoundTrip = jsonRoundTrip && roundTrip.driveline.layout == preset.layout
            && roundTrip.driveline.gearRatios == document.driveline.gearRatios
            && roundTrip.driveline.frontTorqueShare == document.driveline.frontTorqueShare
            && roundTrip.driveline.rearLsdTorqueCapacity == document.driveline.rearLsdTorqueCapacity
            && roundTrip.driveline.centreLsdStiffness == document.driveline.centreLsdStiffness
            && roundTrip.vehicle.mass == document.vehicle.mass
            && roundTrip.track.width == document.track.width;
    }
    check(jsonRoundTrip, "driveline layout JSON round-trip preserves preset fields");
    check(parseDrivePreset(R"({"driveline": {"layout": "RWD"}})").driveline.layout
              == DriveLayout::rearWheelDrive,
          "preset accepts normalized driveline layout names");

    DrivePreset custom = loadDrivePreset(configsDir / "r8-oval.json");
    custom.vehicle.mass = 1475.0;
    custom.vehicle.antiRollStiffnessFront = 9000.0;
    custom.driveline.frontTorqueShare = 0.62;
    custom.driveline.gearRatios = {3.4, 2.3, 1.6, 1.2, 0.97, 0.8};
    custom.driveline.rearLsdTorqueCapacity = 333.0;
    custom.driveline.centreLsdStiffness = 777.0;
    custom.track.width = 13.0;
    const auto customGears = custom.driveline.gearRatios;
    applyDriveLayout(custom, DriveLayout::frontWheelDrive);
    check(custom.driveline.layout == DriveLayout::frontWheelDrive
          && custom.driveline.frontTorqueShare == 0.62
          && custom.driveline.gearRatios == customGears
          && custom.driveline.rearLsdTorqueCapacity == 333.0
          && custom.driveline.centreLsdStiffness == 777.0
          && custom.vehicle.mass == 1475.0
          && custom.vehicle.antiRollStiffnessFront == 9000.0
          && custom.track.width == 13.0
          && custom.track.centerline.size() == defaults.track.centerline.size(),
          "driveline layout override preserves custom vehicle, driveline and track fields");
    bool invalidLayoutRejected = false;
    try {
        applyDriveLayout(custom, static_cast<DriveLayout>(9));
    } catch (const std::invalid_argument&) { invalidLayoutRejected = true; }
    check(invalidLayoutRejected && custom.driveline.layout == DriveLayout::frontWheelDrive,
          "invalid driveline layout override rejected without mutating preset");

    // Locked equal-speed torque split for each layout.
    constexpr double dt = 1e-5;
    const DrivelineConfig base = defaults.driveline;
    const double ratio = base.totalRatio(1);
    const std::array<double, 4> omega{10.0, 10.0, 10.0, 10.0};
    const std::array<double, 4> inertia{2.0, 2.0, 2.0, 2.0};
    const std::array<double, 4> load{};
    auto lockedSplit = [&](DriveLayout layout, double frontShare) {
        DrivelineConfig config = base;
        config.layout = layout;
        config.frontTorqueShare = frontShare;
        return Driveline(config).coupleWheels(ratio * 10.0, 200.0, 0.37, omega, inertia, load,
                                              {1.0, 1, 0.0}, dt);
    };
    const auto awdSplit = lockedSplit(DriveLayout::allWheelDrive, 0.40);
    const auto awdCustomSplit = lockedSplit(DriveLayout::allWheelDrive, 0.62);
    const auto rwdSplit = lockedSplit(DriveLayout::rearWheelDrive, 0.40);
    const auto fwdSplit = lockedSplit(DriveLayout::frontWheelDrive, 0.40);
    double awdTotal = 0.0, awdCustomTotal = 0.0;
    for (double torque : awdSplit.wheelTorque) awdTotal += torque;
    for (double torque : awdCustomSplit.wheelTorque) awdCustomTotal += torque;
    metric("layout AWD locked front share", (awdSplit.wheelTorque[0] + awdSplit.wheelTorque[1]) / awdTotal);
    metric("layout AWD 0.62 locked front share",
           (awdCustomSplit.wheelTorque[0] + awdCustomSplit.wheelTorque[1]) / awdCustomTotal);
    check(awdSplit.aggregate.locked && awdTotal > 1.0
          && std::abs((awdSplit.wheelTorque[0] + awdSplit.wheelTorque[1]) / awdTotal - 0.40) < 1e-9
          && std::abs((awdCustomSplit.wheelTorque[0] + awdCustomSplit.wheelTorque[1]) / awdCustomTotal - 0.62) < 1e-9,
          "AWD locked per-wheel split follows configured front torque share");
    check(rwdSplit.wheelTorque[0] == 0.0 && rwdSplit.wheelTorque[1] == 0.0
          && rwdSplit.wheelTorque[2] > 1.0 && std::abs(rwdSplit.wheelTorque[2] - rwdSplit.wheelTorque[3]) < 1e-9,
          "RWD driveline locks front wheels at zero drive torque");
    check(fwdSplit.wheelTorque[2] == 0.0 && fwdSplit.wheelTorque[3] == 0.0
          && fwdSplit.wheelTorque[0] > 1.0 && std::abs(fwdSplit.wheelTorque[0] - fwdSplit.wheelTorque[1]) < 1e-9,
          "FWD driveline locks rear wheels at zero drive torque");

    // DriveSession straight-line launch: per-wheel drive torque and acceleration
    // for each layout. Engine zero-load code does not read the layout.
    DriveOptions options;
    options.threads = defaultWorkerCount();
    struct LaunchResult {
        double maxFront{}, maxRear{}, meanFrontShare{}, speedKmh{}, finalRpm{};
        bool finite{true};
    };
    auto runLaunch = [&](DriveLayout layout, double frontShare) {
        DrivelineConfig driveline = base;
        driveline.layout = layout;
        driveline.frontTorqueShare = frontShare;
        DriveSession session(cfg, driveline, defaults.vehicle, defaults.track, options);
        for (int i = 0; i < 85; ++i) session.advance(DriverInput{}, 0.02);
        DriverInput launch;
        launch.throttle = 0.85;
        LaunchResult result;
        double shareSum = 0.0;
        int shareCount = 0;
        for (int i = 0; i < 260; ++i) {
            session.advance(launch, 0.005);
            const auto telemetry = session.telemetry();
            const double front = telemetry.wheelDriveTorque[0] + telemetry.wheelDriveTorque[1];
            const double rear = telemetry.wheelDriveTorque[2] + telemetry.wheelDriveTorque[3];
            result.maxFront = std::max(result.maxFront, std::abs(front));
            result.maxRear = std::max(result.maxRear, std::abs(rear));
            if (front + rear > 100.0) {
                shareSum += front / (front + rear);
                ++shareCount;
            }
            result.finite = result.finite && std::isfinite(front) && std::isfinite(rear)
                && std::isfinite(telemetry.speedKmh) && std::isfinite(telemetry.rpm);
        }
        const auto finalTelemetry = session.telemetry();
        result.speedKmh = finalTelemetry.speedKmh;
        result.finalRpm = finalTelemetry.rpm;
        result.meanFrontShare = shareCount > 0 ? shareSum / shareCount : 0.0;
        result.finite = result.finite && session.engine().profile().retries == 0;
        return result;
    };
    const auto awdLaunch = runLaunch(DriveLayout::allWheelDrive, 0.40);
    const auto rwdLaunch = runLaunch(DriveLayout::rearWheelDrive, 0.40);
    const auto fwdLaunch = runLaunch(DriveLayout::frontWheelDrive, 0.40);
    metric("layout launch AWD speed km/h", awdLaunch.speedKmh);
    metric("layout launch AWD front torque share", awdLaunch.meanFrontShare);
    metric("layout launch AWD max front/rear Nm", std::min(awdLaunch.maxFront, awdLaunch.maxRear));
    metric("layout launch RWD speed km/h", rwdLaunch.speedKmh);
    metric("layout launch RWD max front drive Nm", rwdLaunch.maxFront);
    metric("layout launch FWD speed km/h", fwdLaunch.speedKmh);
    metric("layout launch FWD max rear drive Nm", fwdLaunch.maxRear);
    check(awdLaunch.finite && rwdLaunch.finite && fwdLaunch.finite,
          "layout launch integration finite with no retries");
    check(awdLaunch.maxFront > 100.0 && awdLaunch.maxRear > 100.0
          && std::abs(awdLaunch.meanFrontShare - 0.40) < 0.05,
          "AWD session launch applies configured front torque share");
    check(rwdLaunch.maxFront < 1e-9 && rwdLaunch.maxRear > 100.0,
          "RWD session drives only rear wheels");
    check(fwdLaunch.maxRear < 1e-9 && fwdLaunch.maxFront > 100.0,
          "FWD session drives only front wheels");
    check(rwdLaunch.speedKmh > 5.0 && fwdLaunch.speedKmh > 5.0 && awdLaunch.speedKmh > 5.0,
          "all three layouts accelerate the car");

    // Fresh-session restart semantics: applying a layout and constructing a
    // session resets time/vehicle/lap state while carrying seeded best-lap and
    // producing deterministic states across repeated restarts.
    DriveOptions seeded = options;
    seeded.seededBestLap = 25.5;
    DriveSession driven(cfg, base, defaults.vehicle, defaults.track, seeded);
    const double startX = driven.vehicleState().x;
    const double startY = driven.vehicleState().y;
    const double startYaw = driven.vehicleState().yaw;
    DriverInput launch;
    launch.throttle = 0.85;
    for (int i = 0; i < 300; ++i) driven.advance(launch, 0.005);
    check(std::abs(driven.vehicleState().x - startX) > 0.5, "layout restart baseline is moving before reset");
    DrivePreset switched = defaults;
    applyDriveLayout(switched, DriveLayout::rearWheelDrive);
    DriveSession restarted(cfg, switched.driveline, switched.vehicle, switched.track, seeded);
    const auto initial = restarted.telemetry();
    check(initial.time == 0.0 && initial.laps == 0 && initial.gear == 1 && initial.targetGear == 1
          && initial.lapTime == 0.0 && initial.bestLapTime == 25.5
          && std::abs(initial.speed) < 1e-12
          && std::abs(restarted.vehicleState().x - startX) < 1e-12
          && std::abs(restarted.vehicleState().y - startY) < 1e-12
          && std::abs(restarted.vehicleState().yaw - startYaw) < 1e-12
          && restarted.driveline().config().layout == DriveLayout::rearWheelDrive,
          "layout change restarts fresh session deterministically with seeded best lap");
    DriveSession repeatA(cfg, switched.driveline, switched.vehicle, switched.track, seeded);
    DriveSession repeatB(cfg, switched.driveline, switched.vehicle, switched.track, seeded);
    for (int i = 0; i < 40; ++i) {
        repeatA.advance(DriverInput{}, 0.005);
        repeatB.advance(DriverInput{}, 0.005);
    }
    check(repeatA.time() == repeatB.time()
          && repeatA.telemetry().rpm == repeatB.telemetry().rpm
          && repeatA.vehicleState().x == repeatB.vehicleState().x
          && repeatA.vehicleState().y == repeatB.vehicleState().y
          && repeatA.telemetry().wheelDriveTorque == repeatB.telemetry().wheelDriveTorque,
          "layout switch restart is deterministic across repeated sessions");
}

void trackCatalogTest(const EngineConfig& cfg, const std::filesystem::path& configsDir) {
    // Catalog ids/labels, aliases and rejection of unknown tracks.
    bool catalog = trackPresets.size() == 3;
    for (const auto& preset : trackPresets) {
        TrackId parsed{};
        catalog = catalog && !preset.idName.empty() && !preset.label.empty()
            && !preset.configFile.empty()
            && trackIdName(preset.id) == preset.idName
            && trackDisplayLabel(preset.id) == preset.label
            && parseTrackId(preset.idName, parsed) && parsed == preset.id;
        catalog = catalog && std::filesystem::is_regular_file(configsDir / preset.configFile);
    }
    TrackId parsed{};
    check(catalog, "track preset catalog resolves every selectable track");
    check(parseTrackId("gp-circuit", parsed) && parsed == TrackId::gp
          && parseTrackId("circuit", parsed) && parsed == TrackId::gp
          && parseTrackId("drag-strip", parsed) && parsed == TrackId::drag
          && parseTrackId("oval-circuit", parsed) && parsed == TrackId::oval,
          "track preset aliases resolve");
    check(!parseTrackId("nurburgring", parsed) && !parseTrackId("", parsed),
          "track preset rejects unknown names");
    check(inferTrackId(configsDir / "r8-gp.json") == TrackId::gp
          && inferTrackId(configsDir / "r8-drag.json") == TrackId::drag
          && inferTrackId(configsDir / "r8-oval.json") == TrackId::oval
          && inferTrackId(configsDir / "custom.json") == TrackId::oval,
          "track preset infers catalog ids from preset filenames");

    // Default procedural oval and the drag strip geometry are unchanged.
    const auto defaults = defaultDrivePreset();
    const auto oval = loadDrivePreset(configsDir / "r8-oval.json");
    check(defaults.track.centerline.size() == oval.track.centerline.size()
          && defaults.track.width == oval.track.width
          && defaults.track.barrierRunoff == oval.track.barrierRunoff,
          "default oval preset dimensions unchanged");
    bool ovalIdentical = true;
    for (std::size_t i = 0; i < oval.track.centerline.size(); ++i) {
        const auto& a = defaults.track.centerline[i];
        const auto& b = oval.track.centerline[i];
        ovalIdentical = ovalIdentical && a.x == b.x && a.y == b.y && a.z == b.z && a.banking == b.banking;
    }
    check(ovalIdentical, "default procedural oval matches r8-oval preset");
    const auto drag = loadDrivePreset(configsDir / "r8-drag.json");
    const Track dragTrack(drag.track);
    check(drag.track.centerline.size() == 192 && drag.track.width == 14.0
          && drag.track.barrierRunoff == 12.0
          && drag.track.centerline.front().x == 0.0 && drag.track.centerline.front().y == 0.0
          && drag.track.centerline.front().z == 0.0 && drag.track.centerline.front().banking == 0.0
          && std::abs(dragTrack.length() - 3376.8715068365) < 1e-6
          && drag.track.centerline.back().x < 0.0 && drag.track.centerline.back().y < 0.0,
          "drag strip preset geometry unchanged");

    // Load r8-gp.json and validate the original closed technical GP circuit.
    const auto gp = loadDrivePreset(configsDir / "r8-gp.json");
    gp.validate();
    check(gp.vehicle.mass == oval.vehicle.mass
          && gp.vehicle.tire.peakFriction == oval.vehicle.tire.peakFriction
          && gp.driveline.layout == oval.driveline.layout
          && gp.driveline.gearRatios == oval.driveline.gearRatios
          && std::abs(gp.driveline.finalDrive - oval.driveline.finalDrive) < 1e-12,
          "GP preset shares the R8-class vehicle and driveline");
    check(gp.track.width == 14.0 && gp.track.barrierRunoff == 12.0
          && gp.track.centerline.size() >= 400,
          "GP preset track dimensions and centerline density");
    const Track gpTrack(gp.track);
    metric("GP track length m", gpTrack.length());
    metric("GP centerline points", static_cast<double>(gp.track.centerline.size()));
    check(gpTrack.length() > 900.0 && gpTrack.length() < 1300.0,
          "GP track length in expected 0.9-1.3 km range");
    const auto& line = gp.track.centerline;
    const std::size_t n = line.size();
    double minX = line.front().x, maxX = minX, minY = line.front().y, maxY = minY;
    double minZ = line.front().z, maxZ = minZ;
    double minSpacing = 1e9, maxSpacing = 0.0;
    bool finite = true;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = line[i];
        const auto& b = line[(i + 1) % n];
        finite = finite && std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
              && std::isfinite(a.banking);
        minX = std::min(minX, a.x); maxX = std::max(maxX, a.x);
        minY = std::min(minY, a.y); maxY = std::max(maxY, a.y);
        minZ = std::min(minZ, a.z); maxZ = std::max(maxZ, a.z);
        const double spacing = std::hypot(b.x - a.x, b.y - a.y);
        minSpacing = std::min(minSpacing, spacing);
        maxSpacing = std::max(maxSpacing, spacing);
    }
    metric("GP bounds x min", minX); metric("GP bounds x max", maxX);
    metric("GP bounds y min", minY); metric("GP bounds y max", maxY);
    metric("GP centerline min spacing m", minSpacing);
    metric("GP centerline max spacing m", maxSpacing);
    check(finite && minX > -80.0 && maxX < 320.0 && minY > -20.0 && maxY < 320.0
          && minZ > -6.0 && maxZ < 6.0,
          "GP centerline finite with expected bounds");
    check(minSpacing > 1.0 && maxSpacing < 3.0,
          "GP centerline segment spacing remains smooth");
    // Start position/tangent and launch straight.
    const auto gpStart = gpTrack.sample(0.0);
    metric("GP start x m", gpStart.x); metric("GP start y m", gpStart.y);
    const double startDx = line[1].x - line[0].x, startDy = line[1].y - line[0].y;
    check(std::abs(gpStart.x - 40.0) < 0.05 && std::abs(gpStart.y) < 0.05
          && startDx > 1.5 && std::abs(startDy) < 0.05
          && std::abs(gpStart.tangentX - 1.0) < 1e-4 && std::abs(gpStart.tangentY) < 1e-4,
          "GP start position and tangent on the main straight");
    // Long main straight ahead of the line.
    double straightAhead = 0.0;
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const double ds = std::hypot(line[i + 1].x - line[i].x, line[i + 1].y - line[i].y);
        if (std::abs(line[i + 1].y - line[i].y) > 1e-3 * std::max(1.0, ds)) break;
        straightAhead += ds;
        if (straightAhead > 400.0) break;
    }
    metric("GP launch straight ahead m", straightAhead);
    check(straightAhead > 200.0, "GP launch run-off straight ahead");
    // Minimum corner radius, both turn directions and banking/elevation.
    double minRadius = 1e9;
    bool leftTurn = false, rightTurn = false;
    int significantCorners = 0;
    double maxBanking = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = line[(i + n - 1) % n];
        const auto& b = line[i];
        const auto& c = line[(i + 1) % n];
        maxBanking = std::max(maxBanking, std::abs(b.banking));
        const double v1x = b.x - a.x, v1y = b.y - a.y;
        const double v2x = c.x - b.x, v2y = c.y - b.y;
        const double cross = v1x * v2y - v1y * v2x;
        const double dot = v1x * v2x + v1y * v2y;
        const double angle = std::atan2(cross, dot);
        if (std::abs(angle) < 1.5e-3) continue;
        const double ds = 0.5 * (std::hypot(v1x, v1y) + std::hypot(v2x, v2y));
        minRadius = std::min(minRadius, ds / std::abs(angle));
        ++significantCorners;
        if (angle > 0.01) leftTurn = true;
        if (angle < -0.01) rightTurn = true;
    }
    metric("GP minimum corner radius m", minRadius);
    check(minRadius > 25.0 && minRadius < 35.0, "GP hairpin radius designed for physics/autopilot");
    check(leftTurn && rightTurn && significantCorners > 80,
          "GP includes left/right corners, hairpin, esses and chicane");
    metric("GP max banking rad", maxBanking);
    metric("GP elevation range m", maxZ - minZ);
    check(maxBanking > 0.01 && maxBanking <= 0.06 && (maxZ - minZ) > 1.0 && (maxZ - minZ) < 6.0,
          "GP moderate banking and elevation data");
    // Self-intersection avoidance and generous separation of non-adjacent sections.
    auto orientation = [](double ax, double ay, double bx, double by, double cx, double cy) {
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    };
    bool intersects = false;
    double minNonAdjacent = 1e9;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = line[i];
        const auto& b = line[(i + 1) % n];
        for (std::size_t j = i + 1; j < n; ++j) {
            const std::size_t separation = std::min(j - i, n - (j - i));
            if (separation < 18) continue;
            const auto& c = line[j];
            const auto& d = line[(j + 1) % n];
            const double o1 = orientation(a.x, a.y, b.x, b.y, c.x, c.y);
            const double o2 = orientation(a.x, a.y, b.x, b.y, d.x, d.y);
            const double o3 = orientation(c.x, c.y, d.x, d.y, a.x, a.y);
            const double o4 = orientation(c.x, c.y, d.x, d.y, b.x, b.y);
            if (((o1 > 0) != (o2 > 0)) && ((o3 > 0) != (o4 > 0))) intersects = true;
            if (separation >= 24)
                minNonAdjacent = std::min(minNonAdjacent, std::hypot(a.x - c.x, a.y - c.y));
        }
    }
    metric("GP minimum non-adjacent section separation m", minNonAdjacent);
    check(!intersects
          && minNonAdjacent > gp.track.width + 2.0 * gp.track.barrierRunoff + 2.0,
          "GP centerline avoids self-intersections and overlapping run-off");
    // Surface/banking query on the GP track at a banked section.
    double bankedS = 0.0;
    for (std::size_t i = 0; i < n; ++i)
        if (line[i].banking > 0.03) { bankedS = static_cast<double>(i) * 2.0; break; }
    const auto bankedSample = gpTrack.sample(bankedS);
    const auto leftSurface = gpTrack.surface(bankedSample.x - bankedSample.tangentY * 3.0,
                                             bankedSample.y + bankedSample.tangentX * 3.0);
    const auto rightSurface = gpTrack.surface(bankedSample.x + bankedSample.tangentY * 3.0,
                                              bankedSample.y - bankedSample.tangentX * 3.0);
    check(leftSurface.height > rightSurface.height + 0.05
          && leftSurface.normalZ < 0.9998 && rightSurface.normalZ < 0.9998,
          "GP banked surface raises left edge like the physics model");

    // Track selection preserves custom vehicle/driveline while replacing track.
    auto custom = parseDrivePreset(R"({
        "vehicle": {"mass_kg": 1475.0, "cg_height_m": 0.43},
        "tire": {"peak_friction": 1.18},
        "suspension": {"anti_roll_rear_n_m": 14000.0},
        "driveline": {"layout": "rwd", "front_torque_share": 0.0,
                      "gear_ratios": [3.4, 2.2, 1.6, 1.25, 1.0, 0.85]}
    })");
    const auto testExecutable = configsDir.parent_path() / "kinetra_tests.exe";
    applyTrackPreset(custom, testExecutable, TrackId::gp);
    check(custom.track.centerline.size() == gp.track.centerline.size()
          && custom.track.centerline.front().x == gp.track.centerline.front().x
          && custom.vehicle.mass == 1475.0 && custom.vehicle.cgHeight == 0.43
          && custom.vehicle.tire.peakFriction == 1.18
          && custom.vehicle.antiRollStiffnessRear == 14000.0
          && custom.driveline.layout == DriveLayout::rearWheelDrive
          && custom.driveline.frontTorqueShare == 0.0
          && custom.driveline.gearRatios[0] == 3.4,
          "track selection preserves custom vehicle and driveline");
    applyTrackPreset(custom, testExecutable, TrackId::drag);
    check(custom.track.centerline.size() == drag.track.centerline.size()
          && custom.track.centerline.front().x == drag.track.centerline.front().x
          && custom.vehicle.mass == 1475.0
          && custom.driveline.layout == DriveLayout::rearWheelDrive,
          "second track switch preserves vehicle/driveline and replaces only track");
    const auto loadedGp = loadTrackPreset(testExecutable, TrackId::gp);
    check(loadedGp.track.centerline.size() == gp.track.centerline.size(),
          "installed track catalog loads GP preset by id");
    // A session constructed from the GP preset starts on the elevated/banked
    // surface at the rotated start line with the track heading.
    DriveOptions options;
    options.threads = 1;
    DriveSession gpSession(cfg, gp.driveline, gp.vehicle, gp.track, options);
    const auto& startState = gpSession.vehicleState();
    check(std::abs(startState.x - gpStart.x) < 1e-6 && std::abs(startState.y - gpStart.y) < 1e-6
          && std::abs(startState.yaw) < 1e-4 && !gpSession.offTrack()
          && std::abs(startState.z - (gpStart.z + gp.vehicle.cgHeight)) < 0.05,
          "GP drive session starts at the line on its surface");
}

void tireAudioTest() {
    TireAudio audio(48000);
    AudioFrame silence{};
    for (int i = 0; i < 128; ++i) silence = audio.sample();
    check(silence.left == 0.0f && silence.right == 0.0f, "tire audio is silent without slip");
    const std::array<double, 4> gripRatio{0.02, -0.01, 0.03, 0.0};
    const std::array<double, 4> gripAngle{0.04, -0.03, 0.05, 0.0};
    check(tireSquealExcitation(gripRatio, gripAngle, 25.0) == 0.0,
          "tire squeal excitation stays silent at normal grip slip");
    const std::array<double, 4> slideRatio{0.0, 0.0, -0.55, -0.5};
    const std::array<double, 4> slideAngle{0.05, 0.05, 0.22, 0.25};
    const double sliding = tireSquealExcitation(slideRatio, slideAngle, 25.0);
    metric("tire squeal excitation sliding", sliding);
    metric("tire squeal excitation low speed", tireSquealExcitation(slideRatio, slideAngle, 2.0));
    check(sliding > 0.7 && tireSquealExcitation(slideRatio, slideAngle, 2.0) < 0.1,
          "tire squeal excitation responds to sliding but not at rest");
    audio.excite(sliding, 25.0);
    double squares = 0.0, peak = 0.0;
    constexpr int frames = 4800;
    for (int i = 0; i < frames; ++i) {
        const auto frame = audio.sample();
        check(std::isfinite(frame.left) && std::isfinite(frame.right), "tire audio remains finite");
        squares += 0.5 * (frame.left * frame.left + frame.right * frame.right);
        peak = std::max({peak, std::abs(double(frame.left)), std::abs(double(frame.right))});
    }
    const double rms = std::sqrt(squares / frames);
    metric("tire audio rms full slip", rms);
    metric("tire audio peak full slip", peak);
    check(rms > 0.02 && peak < 0.35, "tire audio produces bounded squeal level");
    audio.excite(0.0, 0.0);
    for (int i = 0; i < 48000; ++i) (void)audio.sample();
    const auto faded = audio.sample();
    check(std::abs(faded.left) < 1e-4f && std::abs(faded.right) < 1e-4f,
          "tire audio decays after slip ends");
}

void startupAudioGateTest() {
    constexpr double dt = 1.0 / 48000.0;
    auto makeState = [](double rpm) {
        EngineState state;
        state.cylinderCount = 4;
        state.cylinderBank.fill(0);
        state.exhaustRunnerLength = 0.48;
        state.exhaustTailLength = 1.24;
        state.omega = rpm * 2.0 * pi / 60.0;
        state.time = dt;
        return state;
    };
    Acoustics cranking(48000, 1.65, 0, false, false);
    auto state = makeState(300.0);
    double earlyPeak = 0.0;
    for (int i = 0; i < 4800; ++i) {
        state.exhaustRunnerPressure[0] = 1.0e5 * std::sin(20.0 * state.angle);
        const auto frames = cranking.update(state);
        for (int f = 0; f < frames.count; ++f)
            earlyPeak = std::max({earlyPeak, std::abs(double(frames.values[f].left)),
                                  std::abs(double(frames.values[f].right))});
        state.time += dt;
        state.angle = wrap(state.angle + state.omega * dt, cycle);
    }
    metric("startup exhaust gate cranking peak", earlyPeak);
    check(earlyPeak < 1e-6, "startup audio gate suppresses low-RPM cranking chatter");
    state.omega = 900.0 * 2.0 * pi / 60.0;
    double runningPeak = 0.0;
    for (int i = 0; i < 28800; ++i) {
        state.exhaustRunnerPressure[0] = 1.0e5 * std::sin(20.0 * state.angle);
        const auto frames = cranking.update(state);
        if (i > 21600) {
            for (int f = 0; f < frames.count; ++f)
                runningPeak = std::max({runningPeak, std::abs(double(frames.values[f].left)),
                                        std::abs(double(frames.values[f].right))});
        }
        state.time += dt;
        state.angle = wrap(state.angle + state.omega * dt, cycle);
    }
    metric("startup exhaust gate running peak", runningPeak);
    check(runningPeak > 0.01, "startup audio gate opens after the engine catches");
}

void audioRealismCandidates(const std::filesystem::path& configDir) {
    const auto v8 = loadConfig(configDir / "v8.json");
    const auto inline4 = loadConfig(configDir / "inline4.json");
    const auto inline6 = loadConfig(configDir / "inline6.json");
    const auto boxer6 = loadConfig(configDir / "boxer6.json");
    // Option parsing, validation and rejection.
    {
        MasteringMode mastering{}; StartupGateMode gate{}; PropagationMode propagation{};
        FlowNoiseMode noise{}; ExhaustSource source{}; ExhaustIrMode ir{};
        check(parseMasteringMode("fixed", mastering) && mastering == MasteringMode::fixedGain,
              "parse mastering fixed");
        check(parseStartupGateMode("state", gate) && gate == StartupGateMode::stateMachine,
              "parse gate state");
        check(parsePropagationMode("path", propagation) && propagation == PropagationMode::pathResolved,
              "parse propagation path");
        check(parseFlowNoiseMode("state", noise) && noise == FlowNoiseMode::stateDriven,
              "parse flow noise state");
        check(parseExhaustSource("outlet-radiation", source) && source == ExhaustSource::outletRadiation,
              "parse outlet radiation source");
        check(parseExhaustIrMode("dry", ir) && ir == ExhaustIrMode::dry, "parse dry exhaust IR");
        check(!parseMasteringMode("bogus", mastering) && !parseExhaustSource("bogus", source),
              "reject invalid audio option values");
        AudioOptions invalid;
        invalid.exhaustStaticGain = 0.0;
        bool rejectedLow = false;
        try { validateAudioOptions(invalid); } catch (const std::invalid_argument&) { rejectedLow = true; }
        invalid.exhaustStaticGain = std::numeric_limits<double>::quiet_NaN();
        bool rejectedNan = false;
        try { validateAudioOptions(invalid); } catch (const std::invalid_argument&) { rejectedNan = true; }
        AudioOptions dryIr;
        dryIr.exhaustIr = ExhaustIrMode::dry;
        AcousticsSetup conflicting;
        conflicting.impulseResponse = configDir / "not-used.wav";
        conflicting.options = dryIr;
        bool rejectedIr = false;
        try { (void)makeAcoustics(v8, conflicting); } catch (const std::invalid_argument&) { rejectedIr = true; }
        check(rejectedLow && rejectedNan && rejectedIr, "reject invalid audio configuration");
    }
    // P1-1 config topology metadata and inline-4 ghost-bank cleanup.
    {
        const auto t4 = acousticTopology(inline4);
        const auto tv8 = acousticTopology(v8);
        const auto t6 = acousticTopology(inline6);
        const auto tb6 = acousticTopology(boxer6);
        check(t4.activeBanks == 1 && t4.bankActive[0] && !t4.bankActive[1] && t4.bankGain[1] == 0.0
              && t4.sourceX[0] == 0.0 && t4.sourceX[1] == 0.0, "inline-4 single-bank topology");
        check(tv8.activeBanks == 2 && tv8.bankGain[0] == 1.0 && tv8.bankGain[1] == 0.86
              && tv8.bankDelaySeconds[1] == 0.00045, "V8 asymmetric bank topology");
        check(t6.activeBanks == 2 && t6.bankGain[0] == t6.bankGain[1]
              && t6.bankDelaySeconds[0] == t6.bankDelaySeconds[1] && tb6.activeBanks == 2
              && tb6.bankGain[0] == tb6.bankGain[1], "inline/boxer six merged-group topology");
    }
    // Helpers for synthetic deterministic states and runs.
    auto makeState = [](double rpm, double time) {
        EngineState state;
        state.cylinderCount = 4;
        state.cylinderBank.fill(0);
        state.exhaustRunnerLength = 0.34;
        state.exhaustTailLength = 1.24;
        state.exhaustOutletRadius = 0.0355;
        state.omega = rpm * 2.0 * pi / 60.0;
        state.time = time;
        return state;
    };
    constexpr double dt48 = 1.0 / 48000.0;
    auto runSynthetic = [&](Acoustics& mixer, double speakerPressure, int frames, double dt,
                            bool flagsValid = false, std::function<void(EngineState&, int)> mutate = {}) {
        EngineState state = makeState(4000.0, dt);
        state.engineFlagsValid = flagsValid;
        if (flagsValid) { state.ignitionOn = true; state.running = true; }
        double peak = 0.0, squares = 0.0;
        std::vector<AudioFrame> output;
        output.reserve(static_cast<std::size_t>(frames));
        for (int i = 0; i < frames; ++i) {
            if (mutate) mutate(state, i);
            for (int c = 0; c < state.cylinderCount; ++c)
                state.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                    speakerPressure * std::sin(2.0 * pi * 100.0 * state.time + 0.5 * c);
            const auto result = mixer.update(state, AudioMix{true, false, false, false});
            for (int f = 0; f < result.count; ++f) {
                const auto frame = result.values[f];
                peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                squares += 0.5 * (frame.left * frame.left + frame.right * frame.right);
                output.push_back(frame);
            }
            state.time += dt;
            state.angle = wrap(state.angle + state.omega * dt, cycle);
        }
        const double rms = output.empty() ? 0.0 : std::sqrt(squares / output.size());
        return std::make_pair(peak, rms);
    };
    // P0-2 fixed-gain mastering, constant pre-limiter gain, limiter safety,
    // legacy envelope contrast, notches and raw diagnostic.
    {
        AudioOptions fixed;
        fixed.mastering = MasteringMode::fixedGain;
        fixed.flowNoise = FlowNoiseMode::stateDriven;
        fixed.exhaustIr = ExhaustIrMode::dry;
        fixed.exhaustStaticGain = 0.013;
        auto small = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, fixed);
        auto large = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, fixed);
        const auto low = runSynthetic(*small, 3000.0, 2400, dt48);
        const auto high = runSynthetic(*large, 6000.0, 2400, dt48);
        const auto dSmall = small->diagnostics();
        const auto dLarge = large->diagnostics();
        const double gainDb = 20.0 * std::log10(std::max(1e-12, high.second / std::max(1e-12, low.second)));
        metric("fixed-gain amplitude step ratio dB", gainDb);
        check(std::abs(gainDb - 6.0206) < 0.1, "fixed-gain transfer is linear before the limiter");
        check(dSmall.minAppliedGain == dSmall.maxAppliedGain
              && std::abs(dSmall.appliedGain - fixed.exhaustStaticGain) < 1e-15
              && dLarge.minAppliedGain == dLarge.maxAppliedGain,
              "fixed-gain pre-limiter gain constant");
        check(dSmall.rawExhaustPeak * fixed.exhaustStaticGain < 0.82, "fixed-gain test below limiter knee");
        auto legacy = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0);
        (void)runSynthetic(*legacy, 3000.0, 2400, dt48);
        const auto dLegacy = legacy->diagnostics();
        check(dLegacy.minAppliedGain < dLegacy.maxAppliedGain * 0.99,
              "legacy AGC gain envelope varies on amplitude step");
        auto loud = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, fixed);
        const auto loudStep = runSynthetic(*loud, 3.0e6, 2400, dt48);
        const auto dLoud = loud->diagnostics();
        metric("fixed-gain soft-limiter peak", loudStep.first);
        check(std::isfinite(loudStep.first) && loudStep.first < 0.97 && loudStep.first > 0.85
              && dLoud.minAppliedGain == dLoud.maxAppliedGain,
              "soft limiter bounds overload without AGC recovery");
        AudioOptions raw = fixed;
        raw.mastering = MasteringMode::raw;
        raw.notchHalfOrder = raw.notchFirstOrder = false;
        auto rawMixer = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, raw);
        AudioOptions fixedNoNotch = fixed;
        fixedNoNotch.notchHalfOrder = fixedNoNotch.notchFirstOrder = false;
        auto fixedNoNotchMixer = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, fixedNoNotch);
        (void)runSynthetic(*rawMixer, 3000.0, 1200, dt48);
        (void)runSynthetic(*fixedNoNotchMixer, 3000.0, 1200, dt48);
        check(rawMixer->diagnostics().outputRms == fixedNoNotchMixer->diagnostics().outputRms,
              "raw diagnostic matches fixed-gain without notches/gate");
        AudioOptions notchOn = fixed;
        notchOn.notchHalfOrder = notchOn.notchFirstOrder = true;
        AudioOptions notchOff = fixed;
        notchOff.notchHalfOrder = notchOff.notchFirstOrder = false;
        auto notchA = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, notchOn);
        auto notchB = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, notchOff);
        // One-cylinder four-stroke firing at 1,200 RPM excites the 0.5 shaft
        // order (10 Hz) removed by the half-order tracking notch.
        auto runOneCylinder = [&](Acoustics& mixer) {
            EngineState state = makeState(1200.0, dt48);
            state.cylinderCount = 1;
            double squares = 0.0;
            int measured = 0;
            for (int i = 0; i < 24000; ++i) {
                state.exhaustRunnerPressure[0] = 1.0e4 * std::sin(0.5 * state.angle);
                const auto result = mixer.update(state, AudioMix{true, false, false, false});
                for (int f = 0; f < result.count; ++f) {
                    if (i >= 12000) {
                        squares += 0.5 * (result.values[f].left * result.values[f].left
                                        + result.values[f].right * result.values[f].right);
                        ++measured;
                    }
                }
                state.time += dt48;
                state.angle = wrap(state.angle + state.omega * dt48, cycle);
            }
            return std::sqrt(squares / std::max(1, measured));
        };
        const double notchRmsOn = runOneCylinder(*notchA);
        const double notchRmsOff = runOneCylinder(*notchB);
        metric("notch 0.5/1.0 order one-cylinder RMS ratio", notchRmsOn / std::max(1e-12, notchRmsOff));
        check(notchRmsOn < notchRmsOff && notchRmsOn > 0.0, "order notches suppress low-order content");
        // Notch flags must also work with the legacy-mastering path (previously
        // the legacy branch ignored notchHalfOrder/notchFirstOrder).
        AudioOptions legacyNotchOn;
        legacyNotchOn.notchHalfOrder = legacyNotchOn.notchFirstOrder = true;
        AudioOptions legacyNotchOff;
        legacyNotchOff.notchHalfOrder = legacyNotchOff.notchFirstOrder = false;
        auto legacyNotchA = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, legacyNotchOn);
        auto legacyNotchB = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, legacyNotchOff);
        const double legacyNotchRmsOn = runOneCylinder(*legacyNotchA);
        const double legacyNotchRmsOff = runOneCylinder(*legacyNotchB);
        metric("legacy notch one-cylinder RMS ratio",
               legacyNotchRmsOn / std::max(1e-12, legacyNotchRmsOff));
        check(legacyNotchRmsOn < legacyNotchRmsOff && legacyNotchRmsOn > 0.0,
              "legacy mastering respects order-notch toggles");
        // Repeat determinism and 48/96 frame contracts for the full candidate.
        AudioOptions candidate;
        candidate.mastering = MasteringMode::fixedGain;
        candidate.startupGate = StartupGateMode::stateMachine;
        candidate.propagation = PropagationMode::pathResolved;
        candidate.flowNoise = FlowNoiseMode::stateDriven;
        candidate.exhaustSource = ExhaustSource::outletRadiation;
        candidate.exhaustIr = ExhaustIrMode::dry;
        candidate.exhaustDirectivity = true;
        candidate.outletRadiationGain = candidateOutletRadiationGain;
        candidate.rateHardening = true;
        auto runCandidate = [&](int rate, double dt, int frames) {
            std::vector<AudioFrame> framesOut;
            Acoustics mixer(v8, rate, 1.65, 0.0, candidate);
            EngineState state = makeState(4000.0, dt);
            state.engineFlagsValid = true;
            state.ignitionOn = state.running = true;
            state.exhaustTemperature = 650.0;
            double peak = 0.0;
            bool finite = true;
            for (int i = 0; i < frames; ++i) {
                state.exhaustFlow[0] = 0.01 * std::sin(2.0 * pi * 160.0 * state.time);
                state.exhaustFlow[1] = 0.01 * std::sin(2.0 * pi * 160.0 * state.time + 0.4);
                state.exhaustVelocity[0] = state.exhaustVelocity[1] = 20.0;
                state.exhaustRunnerPressure[0] = 5000.0 * std::sin(2.0 * pi * 200.0 * state.time);
                const auto result = mixer.update(state, AudioMix{true, true, true, true});
                for (int f = 0; f < result.count; ++f) {
                    const auto frame = result.values[f];
                    finite = finite && std::isfinite(frame.left) && std::isfinite(frame.right);
                    peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                    framesOut.push_back(frame);
                }
                state.time += dt;
                state.angle = wrap(state.angle + state.omega * dt, cycle);
            }
            check(finite && peak < 1.0 && peak >= 0.0, "candidate audio finite and bounded");
            metric(rate == 48000 ? "candidate 48 kHz peak" : "candidate 96 kHz peak", peak);
            return framesOut;
        };
        const auto frames48 = runCandidate(48000, 1.0 / 48000.0, 2400);
        const auto repeat48 = runCandidate(48000, 1.0 / 48000.0, 2400);
        const auto frames96 = runCandidate(96000, 1.0 / 96000.0, 4800);
        check(!frames48.empty() && frames48.size() == repeat48.size(), "candidate repeat frame count");
        for (std::size_t i = 0; i < frames48.size(); ++i)
            check(frames48[i].left == repeat48[i].left && frames48[i].right == repeat48[i].right,
                  "candidate repeat determinism");
        check(std::abs(static_cast<long long>(frames96.size())
                       - 2 * static_cast<long long>(frames48.size())) <= 2,
              "candidate 48/96 frame count");
        // Options must be configured before the first update.
        auto configured = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, candidate);
        (void)runSynthetic(*configured, 1000.0, 64, dt48);
        bool configureRejected = false;
        try { configured->configure(candidate); } catch (const std::logic_error&) { configureRejected = true; }
        check(configureRejected, "reject configuring audio options after first update");
    }
    // P0-3 startup/shutdown state machine with re-arm, reset and continuity.
    {
        AudioOptions gate;
        gate.mastering = MasteringMode::fixedGain;
        gate.startupGate = StartupGateMode::stateMachine;
        gate.flowNoise = FlowNoiseMode::stateDriven;
        gate.exhaustIr = ExhaustIrMode::dry;
        gate.exhaustStaticGain = 0.013;
        auto mixerPtr = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, gate);
        Acoustics& mixer = *mixerPtr;
        EngineState state = makeState(250.0, dt48);
        state.engineFlagsValid = true;
        state.ignitionOn = true;
        state.starterActive = true;
        state.running = false;
        state.fuelEnabled = false;
        double crankingPeak = 0.0, maxGateStep = 0.0;
        auto press = [&] {
            for (int c = 0; c < state.cylinderCount; ++c)
                state.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                    1.0e5 * std::sin(20.0 * state.angle);
        };
        auto advance = [&](int frames, double& peak) {
            peak = 0.0;
            for (int i = 0; i < frames; ++i) {
                press();
                const double before = mixer.startupGateGain();
                const auto result = mixer.update(state, AudioMix{true, false, false, false});
                maxGateStep = std::max(maxGateStep, std::abs(mixer.startupGateGain() - before));
                for (int f = 0; f < result.count; ++f)
                    peak = std::max({peak, double(std::abs(result.values[f].left)),
                                     double(std::abs(result.values[f].right))});
                state.time += dt48;
                state.angle = wrap(state.angle + state.omega * dt48, cycle);
            }
        };
        double peak = 0.0;
        advance(2400, peak);
        crankingPeak = peak;
        metric("state gate cranking peak", crankingPeak);
        check(mixer.startupGateState() == StartupGateState::cranking && crankingPeak == 0.0,
              "state gate suppresses cranking chatter");
        state.starterActive = false;
        state.running = true;
        state.fuelEnabled = true;
        state.omega = 900.0 * 2.0 * pi / 60.0;
        advance(33600, peak);
        const double runningPeak = peak;
        metric("state gate running peak", runningPeak);
        check(mixer.startupGateState() == StartupGateState::running && runningPeak > 0.01
              && maxGateStep <= 0.01, "state gate opens after catch without discontinuities");
        // Ignition off while still spinning: keep run-down pumping audible
        // until the engine slows below the stop threshold, then fade/re-arm.
        state.ignitionOn = false;
        state.running = false;
        state.fuelEnabled = false;
        advance(2400, peak);
        check(mixer.startupGateState() == StartupGateState::running
              && mixer.startupGateGain() > 0.99 && peak > 0.01,
              "ignition-off run-down keeps exhaust audible while spinning");
        state.omega = 0.0;
        advance(24000, peak);
        double quietRms = 0.0;
        {
            double squares = 0.0;
            int count = 0;
            for (int i = 0; i < 9600; ++i) {
                press();
                const auto result = mixer.update(state, AudioMix{true, false, false, false});
                const double scale = i >= 4800 ? 1.0 : 0.0;
                for (int f = 0; f < result.count; ++f) {
                    squares += scale * 0.5 * (result.values[f].left * result.values[f].left
                                            + result.values[f].right * result.values[f].right);
                    count += static_cast<int>(scale);
                }
                state.time += dt48;
            }
            quietRms = count > 0 ? std::sqrt(squares / count) : 0.0;
        }
        metric("state gate shutdown late RMS", quietRms);
        check(mixer.startupGateState() == StartupGateState::off && quietRms < 0.001,
              "shutdown settles below -60 dBFS and re-arms");
        // Cold restart after off: cranking must be muted again, then open.
        state.ignitionOn = true;
        state.starterActive = true;
        state.running = false;
        state.fuelEnabled = false;
        state.omega = 250.0 * 2.0 * pi / 60.0;
        advance(1200, peak);
        check(mixer.startupGateState() == StartupGateState::cranking && peak == 0.0,
              "restart re-arms cranking mute");
        state.starterActive = false;
        state.running = true;
        state.omega = 900.0 * 2.0 * pi / 60.0;
        advance(33600, peak);
        check(mixer.startupGateState() == StartupGateState::running && peak > 0.01,
              "restart opens after catch");
        // Stall with ignition on.
        state.running = false;
        state.fuelEnabled = false;
        state.omega = 200.0 * 2.0 * pi / 60.0;
        advance(24000, peak);
        check(mixer.startupGateState() == StartupGateState::off && mixer.startupGateGain() == 0.0,
              "stall re-arms the gate");
        // Warm first state opens immediately; reset re-arms.
        auto warmPtr = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, gate);
        Acoustics& warm = *warmPtr;
        EngineState warmState = makeState(900.0, dt48);
        warmState.engineFlagsValid = true;
        warmState.ignitionOn = true;
        warmState.running = true;
        for (int c = 0; c < warmState.cylinderCount; ++c)
            warmState.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                1.0e5 * std::sin(20.0 * warmState.angle);
        const auto first = warm.update(warmState, AudioMix{true, false, false, false});
        check(warm.startupGateState() == StartupGateState::running && warm.startupGateGain() == 1.0
              && first.count > 0, "warm first state opens immediately");
        warm.resetStartupGate();
        check(warm.startupGateState() == StartupGateState::off && warm.startupGateGain() == 0.0,
              "reset re-arms startup gate");
        check(maxGateStep <= 0.01, "state gate sample-to-sample continuity");
    }
    // P1-1 temperature/path-resolved travel time and inline-4 ghost removal.
    {
        AudioOptions path;
        path.propagation = PropagationMode::pathResolved;
        path.mastering = MasteringMode::raw;
        path.flowNoise = FlowNoiseMode::stateDriven;
        path.exhaustIr = ExhaustIrMode::dry;
        path.exhaustStaticGain = 1.0;
        auto travelTime = [&](const EngineConfig& cfg, double temperature, double lengthScale, const AudioOptions& options) {
            auto mixer = std::make_unique<Acoustics>(cfg, 48000, 1.65, 0.0, options);
            EngineState state = makeState(4000.0, dt48);
            state.exhaustRunnerLength = 0.34 * lengthScale;
            state.exhaustTailLength = 1.24 * lengthScale;
            state.exhaustTemperature = temperature;
            for (int i = 0; i < 64; ++i) {
                (void)mixer->update(state, AudioMix{true, false, false, false});
                state.time += dt48;
            }
            return mixer->diagnostics();
        };
        const double totalLength = 0.34 + 1.24;
        const double speed800 = std::sqrt(gammaGas * gasR * 800.0);
        const double expected = totalLength / speed800;
        const auto d800 = travelTime(v8, 800.0, 1.0, path);
        const auto d400 = travelTime(v8, 400.0, 1.0, path);
        const auto d800Long = travelTime(v8, 800.0, 2.0, path);
        const auto legacyT = travelTime(v8, 800.0, 1.0, AudioOptions{});
        metric("path-resolved travel time 800 K s", d800.travelTimeSeconds[0]);
        check(std::abs(d800.travelTimeSeconds[0] - expected) / expected < 0.01,
              "uniform-temperature travel time matches L/c(T)");
        check(d400.travelTimeSeconds[0] > d800.travelTimeSeconds[0]
              && std::abs(d400.travelTimeSeconds[0] / d800.travelTimeSeconds[0]
                          - std::sqrt(800.0 / 400.0)) < 0.01,
              "travel time tracks temperature");
        check(std::abs(d800Long.travelTimeSeconds[0] / d800.travelTimeSeconds[0] - 2.0) < 0.01,
              "travel time tracks path length");
        check(std::abs(legacyT.travelTimeSeconds[0] - totalLength / 343.2) < 1e-6,
              "legacy constant travel-time path remains available");
        // Inline-4: single centered bank, no ghost-bank radiation; legacy stays A/B selectable.
        AudioOptions pathInline = path;
        auto runInline4 = [&](const AudioOptions& options) {
            auto mixer = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, options);
            EngineState state = makeState(4000.0, dt48);
            state.cylinderCount = 1;
            state.cylinderBank[0] = 0;
            double leftSquares = 0.0, rightSquares = 0.0, diff = 0.0, peak = 0.0;
            for (int i = 0; i < 2400; ++i) {
                state.exhaustRunnerPressure[0] = 1.0e4 * std::sin(2.0 * pi * 200.0 * state.time);
                const auto result = mixer->update(state, AudioMix{true, false, false, false});
                for (int f = 0; f < result.count; ++f) {
                    const auto frame = result.values[f];
                    leftSquares += frame.left * frame.left;
                    rightSquares += frame.right * frame.right;
                    diff = std::max(diff, double(std::abs(frame.left - frame.right)));
                    peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                }
                state.time += dt48;
                state.angle = wrap(state.angle + state.omega * dt48, cycle);
            }
            return std::tuple<double, double, double, double>{std::sqrt(leftSquares / 2400.0),
                std::sqrt(rightSquares / 2400.0), diff, peak};
        };
        const auto [lPath, rPath, diffPath, peakPath] = runInline4(pathInline);
        AudioOptions legacyInline = path;
        legacyInline.propagation = PropagationMode::legacy;
        const auto [lLegacy, rLegacy, diffLegacy, peakLegacy] = runInline4(legacyInline);
        metric("inline-4 path stereo difference", diffPath);
        metric("inline-4 legacy stereo difference", diffLegacy);
        check(peakPath > 0.001 && std::abs(lPath - rPath) < 1e-5 * std::max(1.0, peakPath),
              "inline-4 path-resolved single centered bank is symmetric");
        check(diffLegacy > 1e-5 && std::abs(lLegacy - rLegacy) > 1e-6,
              "inline-4 legacy V8-offset source remains selectable for A/B");
        auto inlineChecker = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, pathInline);
        EngineState ghostState = makeState(4000.0, dt48);
        ghostState.cylinderCount = 1;
        ghostState.cylinderBank[0] = 1;
        double ghostPeak = 0.0;
        for (int i = 0; i < 480; ++i) {
            ghostState.exhaustRunnerPressure[0] = 1.0e4 * std::sin(2.0 * pi * 200.0 * ghostState.time);
            const auto result = inlineChecker->update(ghostState, AudioMix{true, false, false, false});
            for (int f = 0; f < result.count; ++f)
                ghostPeak = std::max({ghostPeak, double(std::abs(result.values[f].left)),
                                      double(std::abs(result.values[f].right))});
            ghostState.time += dt48;
        }
        check(ghostPeak == 0.0 && inlineChecker->topology().activeBanks == 1,
              "inline-4 inactive bank cannot radiate a ghost source");
    }
    // P1-2 outlet radiation, analytical directivity and dry modal IR.
    {
        const double dOn = radiationDirectivity(1.0, 0.0);
        const double dQuarter = radiationDirectivity(0.0, 0.0);
        const double dBack = radiationDirectivity(-1.0, 0.0);
        const double dMach = radiationDirectivity(1.0, 0.4);
        metric("directivity on-axis M0", dOn);
        metric("directivity 90deg", dQuarter);
        metric("directivity on-axis M0.4", dMach);
        check(std::abs(dOn - 1.0) < 1e-12 && std::abs(dQuarter - 0.5) < 1e-12
              && std::abs(dBack) < 1e-12 && std::abs(dMach - 1.0 / 0.36) < 1e-9,
              "analytical open-pipe directivity law");
        AudioOptions outlet;
        outlet.mastering = MasteringMode::raw;
        outlet.propagation = PropagationMode::pathResolved;
        outlet.flowNoise = FlowNoiseMode::stateDriven;
        outlet.exhaustSource = ExhaustSource::outletRadiation;
        outlet.exhaustIr = ExhaustIrMode::dry;
        outlet.exhaustStaticGain = 1.0;
        outlet.exhaustJetNoiseGain = 1e-12;
        auto runFlow = [&](Acoustics& mixer, double flowAmplitude, int frames, double dt, bool tails = false) {
            EngineState state = makeState(4000.0, dt);
            state.cylinderCount = 1;
            state.cylinderBank[0] = 0;
            state.exhaustTemperature = 600.0;
            state.exhaustPressure = atmosphere;
            double squares = 0.0, peak = 0.0, tailSquares = 0.0;
            int measured = 0, tailFrames = 0;
            for (int i = 0; i < frames; ++i) {
                const double time = state.time;
                const double amplitude = flowAmplitude * (tails && i >= frames / 2 ? 0.0 : 1.0);
                state.exhaustFlow[0] = amplitude * std::sin(2.0 * pi * 137.0 * time);
                const auto result = mixer.update(state, AudioMix{true, false, false, false});
                for (int f = 0; f < result.count; ++f) {
                    const auto frame = result.values[f];
                    if (!tails || i < frames / 2) {
                        if (i >= frames / 4) {
                            squares += frame.left * frame.left;
                            ++measured;
                        }
                    }
                    if (tails && i >= frames / 2 + 480) {
                        tailSquares += frame.left * frame.left;
                        ++tailFrames;
                    }
                    peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                }
                state.time += dt;
            }
            const double tailRms = tailFrames > 0 ? std::sqrt(tailSquares / tailFrames) : 0.0;
            return std::tuple<double, double, double>{peak, measured > 0 ? std::sqrt(squares / measured) : 0.0,
                                                      tailRms};
        };
        auto flowSmall = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, outlet);
        auto flowLarge = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, outlet);
        const auto [peakSmall, rmsSmall, tailSmall] = runFlow(*flowSmall, 0.005, 9600, dt48);
        const auto [peakLarge, rmsLarge, tailLarge] = runFlow(*flowLarge, 0.010, 9600, dt48);
        check(rmsSmall > 1e-5 && std::abs(rmsLarge / rmsSmall - 2.0) < 0.02,
              "outlet radiation source scales linearly with volume flow acceleration");
        metric("outlet radiation tail RMS", tailSmall);
        check(peakLarge < 1.0, "outlet radiation source bounded");
        // Zero flow and zero exit velocity produce no exhaust radiation or jet noise.
        auto zeroFlow = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, outlet);
        EngineState zeroState = makeState(4000.0, dt48);
        zeroState.cylinderCount = 1;
        zeroState.exhaustTemperature = 600.0;
        double zeroPeak = 0.0;
        for (int i = 0; i < 2400; ++i) {
            const auto result = zeroFlow->update(zeroState, AudioMix{true, false, false, false});
            for (int f = 0; f < result.count; ++f)
                zeroPeak = std::max({zeroPeak, double(std::abs(result.values[f].left)),
                                     double(std::abs(result.values[f].right))});
            zeroState.time += dt48;
        }
        check(zeroPeak == 0.0, "zero outlet flow gives zero state-driven exhaust output");
        // Dry modal IR removes the procedural modal tail while remaining deterministic.
        AudioOptions procedural = outlet;
        procedural.exhaustIr = ExhaustIrMode::procedural;
        auto flowDry = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, outlet);
        auto flowProc = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, procedural);
        const auto [pDry, rDry, tailDry] = runFlow(*flowDry, 0.01, 12000, dt48, true);
        const auto [pProc, rProc, tailProc] = runFlow(*flowProc, 0.01, 12000, dt48, true);
        metric("dry IR tail RMS", tailDry);
        metric("procedural IR tail RMS", tailProc);
        check(tailDry < tailProc * 0.1 && pDry != pProc && rDry > 0.0 && rProc > 0.0,
              "dry exhaust IR removes duplicate procedural modal tail");
        // Analytical directivity test through the spatial paths (one centered bank).
        auto directivityTest = [&](double listenerOffset, double exitVelocity) {
            AudioOptions without = outlet;
            without.exhaustDirectivity = false;
            AudioOptions with = outlet;
            with.exhaustDirectivity = true;
            auto plain = std::make_unique<Acoustics>(inline4, 48000, 1.65, listenerOffset, without);
            auto shaped = std::make_unique<Acoustics>(inline4, 48000, 1.65, listenerOffset, with);
            auto run = [&](Acoustics& mixer) {
                EngineState state = makeState(4000.0, dt48);
                state.cylinderCount = 1;
                state.cylinderBank[0] = 0;
                state.exhaustTemperature = 600.0;
                state.exhaustPressure = atmosphere;
                state.exhaustVelocity[0] = exitVelocity;
                double l = 0.0, r = 0.0; int n = 0;
                for (int i = 0; i < 9600; ++i) {
                    state.exhaustFlow[0] = 0.01 * std::sin(2.0 * pi * 137.0 * state.time);
                    const auto result = mixer.update(state, AudioMix{true, false, false, false});
                    for (int f = 0; f < result.count; ++f) {
                        if (i >= 4800) {
                            l += result.values[f].left * result.values[f].left;
                            r += result.values[f].right * result.values[f].right;
                            ++n;
                        }
                    }
                    state.time += dt48;
                }
                return std::pair<double, double>{std::sqrt(l / n), std::sqrt(r / n)};
            };
            const auto base = run(*plain);
            const auto dir = run(*shaped);
            const double hot = std::sqrt(gammaGas * gasR * 600.0);
            const double mach = exitVelocity / hot;
            for (int ear = 0; ear < 2; ++ear) {
                const double earX = listenerOffset + (ear == 0 ? -0.0875 : 0.0875);
                const double dx = 1.65, dy = earX, dz = 1.18 - 0.29;
                const double cosTheta = dx / std::sqrt(dx * dx + dy * dy + dz * dz);
                const double expected = radiationDirectivity(cosTheta, mach);
                const double measured = (ear == 0 ? dir.first / base.first : dir.second / base.second);
                const double errorDb = std::abs(20.0 * std::log10(std::max(1e-9, measured / expected)));
                metric("directivity measured/expected error dB", errorDb);
                check(errorDb < 1.0, "pipe directivity matches analytical law within 1 dB");
            }
        };
        directivityTest(0.0, 25.0);
        directivityTest(0.8, 25.0);
    }
    // P1-3 state-driven flow noise, velocity exponents and load mix.
    {
        AudioOptions noise;
        noise.mastering = MasteringMode::raw;
        noise.propagation = PropagationMode::pathResolved;
        noise.flowNoise = FlowNoiseMode::stateDriven;
        noise.exhaustIr = ExhaustIrMode::dry;
        noise.exhaustStaticGain = 1.0;
        noise.exhaustJetNoiseGain = 1e-12;
        noise.intakeNoiseGain = 1e-9;
        // Zero flow/load: intake/turbulence and exhaust jet noise are exactly zero.
        auto zeroIntake = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, noise);
        EngineState zeroIntakeState = makeState(0.0, dt48);
        zeroIntakeState.engineFlagsValid = true;
        zeroIntakeState.ignitionOn = true;
        zeroIntakeState.running = true;
        zeroIntakeState.pedal = zeroIntakeState.throttle = 0.0;
        double zeroIntakePeak = 0.0;
        for (int i = 0; i < 2400; ++i) {
            const auto result = zeroIntake->update(zeroIntakeState, AudioMix{false, true, false, true});
            for (int f = 0; f < result.count; ++f)
                zeroIntakePeak = std::max({zeroIntakePeak, double(std::abs(result.values[f].left)),
                                           double(std::abs(result.values[f].right))});
            zeroIntakeState.time += dt48;
        }
        check(zeroIntakePeak == 0.0, "zero flow/load state-driven flow noise is silent");
        // Intake turbulence RMS scales with velocity^2 when bandwidth is saturated.
        auto intakeRms = [&](double velocity, const AudioOptions& options) {
            auto mixer = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, options);
            EngineState state = makeState(4000.0, dt48);
            state.inletVelocity[0] = state.inletVelocity[1] = velocity;
            double squares = 0.0;
            for (int i = 0; i < 24000; ++i) {
                const auto result = mixer->update(state, AudioMix{false, false, false, true});
                for (int f = 0; f < result.count; ++f) {
                    if (i >= 12000)
                        squares += 0.5 * (result.values[f].left * result.values[f].left
                                        + result.values[f].right * result.values[f].right);
                }
                state.time += dt48;
            }
            return std::sqrt(squares / 12000.0);
        };
        const double intake300 = intakeRms(300.0, noise);
        const double intake600 = intakeRms(600.0, noise);
        metric("intake turbulence velocity^2 RMS ratio", intake600 / std::max(1e-30, intake300));
        check(intake300 > 0.0 && std::abs(intake600 / intake300 - 4.0) < 0.02,
              "intake turbulence amplitude follows velocity squared");
        // Exhaust jet noise RMS scales with exit velocity^4 (Lighthill scaling).
        AudioOptions jet = noise;
        jet.exhaustJetNoiseGain = 1e-3;
        auto jetRms = [&](double velocity) {
            auto mixer = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, jet);
            EngineState state = makeState(4000.0, dt48);
            state.cylinderCount = 1;
            state.cylinderBank[0] = 0;
            state.exhaustTemperature = 600.0;
            state.exhaustPressure = atmosphere;
            state.exhaustVelocity[0] = velocity;
            double squares = 0.0;
            for (int i = 0; i < 24000; ++i) {
                const auto result = mixer->update(state, AudioMix{true, false, false, false});
                for (int f = 0; f < result.count; ++f) {
                    if (i >= 12000)
                        squares += 0.5 * (result.values[f].left * result.values[f].left
                                        + result.values[f].right * result.values[f].right);
                }
                state.time += dt48;
            }
            return std::sqrt(squares / 12000.0);
        };
        const double jet10 = jetRms(10.0);
        const double jet20 = jetRms(20.0);
        metric("exhaust jet noise velocity^4 RMS ratio", jet20 / std::max(1e-30, jet10));
        check(jet10 > 0.0 && std::abs(jet20 / jet10 - 16.0) < 0.5,
              "exhaust jet noise amplitude follows velocity fourth power");
        // Load-dependent intake/mechanical mix.
        auto layerGainFor = [&](double pedal, const AudioOptions& options) {
            auto mixer = std::make_unique<Acoustics>(inline4, 48000, 1.65, 0.0, options);
            EngineState state = makeState(4000.0, dt48);
            state.pedal = pedal;
            state.throttle = pedal;
            for (int i = 0; i < 12000; ++i) {
                (void)mixer->update(state, AudioMix{false, true, true, false});
                state.time += dt48;
            }
            return mixer->diagnostics().layerGain;
        };
        const auto lowLoad = layerGainFor(0.0, noise);
        const auto highLoad = layerGainFor(1.0, noise);
        metric("load-mix intake low load gain", lowLoad[1]);
        metric("load-mix intake high load gain", highLoad[1]);
        check(std::abs(lowLoad[1] - 0.35) < 0.01 && std::abs(highLoad[1] - 1.0) < 0.01
              && lowLoad[2] < highLoad[2], "load-dependent layer mix follows pedal/throttle");
    }
    // P2-4 48/96 consistency for deterministic state-driven chain is covered by
    // runCandidate above; the mechanical structural layer must also stay at
    // the same physical gain across rates, and repeats must remain identical.
    {
        AudioOptions same;
        same.mastering = MasteringMode::fixedGain;
        same.flowNoise = FlowNoiseMode::stateDriven;
        same.rateHardening = true;
        auto a = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, same);
        auto b = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, same);
        const auto ra = runSynthetic(*a, 4000.0, 1200, dt48);
        const auto rb = runSynthetic(*b, 4000.0, 1200, dt48);
        check(ra.first == rb.first && ra.second == rb.second, "fixed-gain repeatability");
        auto mechanicalRms = [&](int rate) {
            auto mixer = std::make_unique<Acoustics>(v8, rate, 1.65, 0.0, same);
            const double dt = 1.0 / rate;
            EngineState state = makeState(4000.0, dt);
            state.engineFlagsValid = true;
            state.ignitionOn = state.running = true;
            double squares = 0.0;
            int frames = 0;
            const int durationFrames = rate / 20;
            for (int i = 0; i < durationFrames; ++i) {
                state.mechanicalForce = 400.0 * std::sin(2.0 * pi * 400.0 * state.time);
                const auto result = mixer->update(state, AudioMix{false, false, true, false});
                for (int f = 0; f < result.count; ++f) {
                    squares += 0.5 * (result.values[f].left * result.values[f].left
                                    + result.values[f].right * result.values[f].right);
                    ++frames;
                }
                state.time += dt;
            }
            return std::sqrt(squares / std::max(1, frames));
        };
        const double mech48 = mechanicalRms(48000);
        const double mech96 = mechanicalRms(96000);
        const double ratioDb = 20.0 * std::log10(mech96 / std::max(1e-30, mech48));
        metric("mechanical 96/48 kHz level ratio dB", ratioDb);
        check(mech48 > 0.0 && std::abs(ratioDb) < 0.5,
              "mechanical structural layer physical gain is rate independent with rate hardening");
    }
    // Conservative repaired candidate preset, gate/mastering interactions and
    // decoupled rate hardening.
    {
        const AudioOptions safe = audioCandidateOptions();
        const AudioOptions defaults = audioDefaultOptions();
        check(defaults.mastering == safe.mastering
              && defaults.startupGate == safe.startupGate
              && defaults.propagation == safe.propagation
              && defaults.flowNoise == safe.flowNoise
              && defaults.exhaustSource == safe.exhaustSource
              && defaults.exhaustIr == safe.exhaustIr
              && defaults.notchHalfOrder == safe.notchHalfOrder
              && defaults.notchFirstOrder == safe.notchFirstOrder
              && defaults.exhaustDirectivity == safe.exhaustDirectivity
              && defaults.rateHardening == safe.rateHardening
              && defaults.loadDependentMix == safe.loadDependentMix,
              "application default audio options use the conservative preset");
        check(safe.mastering == MasteringMode::legacy
              && safe.startupGate == StartupGateMode::stateMachine
              && safe.propagation == PropagationMode::pathResolved
              && safe.flowNoise == FlowNoiseMode::legacy
              && safe.exhaustSource == ExhaustSource::runner
              && safe.exhaustIr == ExhaustIrMode::procedural
              && safe.notchHalfOrder && safe.notchFirstOrder
              && !safe.exhaustDirectivity && !safe.rateHardening
              && !safe.loadDependentMix,
              "conservative candidate keeps legacy timbre/level anchors");
        const AudioOptions full = audioCandidateFullOptions();
        check(full.mastering == MasteringMode::fixedGain
              && full.startupGate == StartupGateMode::stateMachine
              && full.propagation == PropagationMode::pathResolved
              && full.flowNoise == FlowNoiseMode::stateDriven
              && full.exhaustSource == ExhaustSource::outletRadiation
              && full.exhaustIr == ExhaustIrMode::dry
              && full.exhaustDirectivity && full.rateHardening
              && full.outletRadiationGain == candidateOutletRadiationGain,
              "full experimental candidate preset remains explicit/reproducible");
        // Legacy mastering + state gate must not mute exhaust (regression for
        // runGate_/candidateGate_ mix-up). Compare warm running level with the
        // plain legacy chain.
        auto legacyRef = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0);
        auto legacyStateGate = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, safe);
        const auto legacyRun = runSynthetic(*legacyRef, 3000.0, 2400, dt48, true);
        const auto safeRun = runSynthetic(*legacyStateGate, 3000.0, 2400, dt48, true);
        metric("conservative candidate / legacy warm running RMS ratio",
               safeRun.second / std::max(1e-30, legacyRun.second));
        check(safeRun.second > 1e-4 && legacyRun.second > 1e-4
              && std::abs(safeRun.second / legacyRun.second - 1.0) < 0.05,
              "legacy mastering with state gate stays audible and level-stable");
        // Gate/mastering combination matrix: every running combination is
        // audible, and state-gated cranking stays muted for legacy+fixed.
        for (const MasteringMode mastering : {MasteringMode::legacy, MasteringMode::fixedGain,
                                              MasteringMode::raw}) {
            for (const StartupGateMode gateMode : {StartupGateMode::legacy,
                                                   StartupGateMode::stateMachine}) {
                AudioOptions opts;
                opts.mastering = mastering;
                opts.startupGate = gateMode;
                opts.exhaustStaticGain = (mastering == MasteringMode::raw) ? 0.013 : 0.013;
                auto running = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, opts);
                const auto run = runSynthetic(*running, 3000.0, 2400, dt48, true);
                check(run.second > 1e-6, "mastering/gate running combination is audible");
                auto cranking = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, opts);
                EngineState state = makeState(250.0, dt48);
                state.engineFlagsValid = true;
                state.ignitionOn = true;
                state.starterActive = true;
                state.running = false;
                for (int i = 0; i < 1200; ++i) {
                    for (int c = 0; c < state.cylinderCount; ++c)
                        state.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                            1.0e5 * std::sin(20.0 * state.angle);
                    const auto frames = cranking->update(state, AudioMix{true, false, false, false});
                    for (int f = 0; f < frames.count; ++f) {
                        if (mastering != MasteringMode::raw) {
                            check(std::abs(frames.values[f].left) == 0.0f
                                  && std::abs(frames.values[f].right) == 0.0f,
                                  "gated cranking stays muted for legacy/fixed mastering");
                        }
                    }
                    state.time += dt48;
                    state.angle = wrap(state.angle + state.omega * dt48, cycle);
                }
            }
        }
        // Outlet-radiation source is defined at the tailpipe exit: its duct
        // flight time is zero by definition while the listener spatial paths
        // remain active.
        AudioOptions outletPath;
        outletPath.propagation = PropagationMode::pathResolved;
        outletPath.exhaustSource = ExhaustSource::outletRadiation;
        auto outletMixer = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, outletPath);
        EngineState outletState = makeState(4000.0, dt48);
        outletState.exhaustTemperature = 900.0;
        outletState.cylinderCount = 1;
        outletState.cylinderBank[0] = 0;
        for (int i = 0; i < 128; ++i) {
            outletState.exhaustFlow[0] = 0.01 * std::sin(2.0 * pi * 137.0 * outletState.time);
            (void)outletMixer->update(outletState, AudioMix{true, false, false, false});
            outletState.time += dt48;
        }
        const auto outletDiag = outletMixer->diagnostics();
        check(outletDiag.travelTimeSeconds[0] == 0.0
              && std::abs(outletDiag.travelTimeSeconds[1] - 0.00045) < 1e-12,
              "outlet-radiation duct travel time is explicitly zero");
        // Decoupled rate hardening: default false leaves the legacy 48 kHz
        // chain unchanged; explicit hardening changes high-rate filtering only.
        AudioOptions plainLegacy;
        auto legacyChainCheck = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, plainLegacy);
        const auto plainRun = runSynthetic(*legacyChainCheck, 3000.0, 2400, dt48);
        check(plainRun.first == legacyRun.first && plainRun.second == legacyRun.second,
              "default audio options remain legacy bit-identical");
        AudioOptions hardened;
        hardened.rateHardening = true;
        auto hardenedMixer = std::make_unique<Acoustics>(v8, 48000, 1.65, 0.0, hardened);
        const auto hardenedRun = runSynthetic(*hardenedMixer, 3000.0, 2400, dt48);
        check(hardenedRun.second > 0.0 && hardenedRun.second != plainRun.second,
              "explicit rate hardening is selectable independently");
    }
}

void audioFidelityExperiments(const std::filesystem::path& configDir) {
    const auto v8 = loadConfig(configDir / "v8.json");
    const auto inline4 = loadConfig(configDir / "inline4.json");
    constexpr double dt48 = 1.0 / 48000.0;
    auto makeState = [](double rpm, double time) {
        EngineState state;
        state.cylinderCount = 4;
        state.cylinderBank.fill(0);
        state.exhaustRunnerLength = 0.34;
        state.exhaustTailLength = 1.24;
        state.exhaustOutletRadius = 0.0355;
        state.omega = rpm * 2.0 * pi / 60.0;
        state.time = time;
        return state;
    };
    // Option validation/rejection for the new fidelity experiment controls.
    {
        const auto rejected = [](const AudioOptions& options) {
            try { validateAudioOptions(options); } catch (const std::invalid_argument&) { return true; }
            return false;
        };
        AudioOptions bad;
        bad.agcCorrectionWeight = -0.1;
        check(rejected(bad), "reject negative AGC correction weight");
        bad = AudioOptions{}; bad.agcCorrectionWeight = 1.1;
        check(rejected(bad), "reject AGC correction weight above one");
        bad = AudioOptions{}; bad.agcCorrectionWeight = std::numeric_limits<double>::quiet_NaN();
        check(rejected(bad), "reject NaN AGC correction weight");
        bad = AudioOptions{}; bad.agcBaseGain = 0.0;
        check(rejected(bad), "reject non-positive AGC base gain");
        bad = AudioOptions{}; bad.proceduralMode430GainDb = -30.0;
        check(rejected(bad), "reject out-of-range procedural 430 Hz gain");
        bad = AudioOptions{}; bad.proceduralMode430GainDb = 20.0;
        check(rejected(bad), "reject high procedural 430 Hz gain");
        bad = AudioOptions{}; bad.proceduralMode430QScale = 0.0;
        check(rejected(bad), "reject non-positive procedural 430 Hz Q scale");
        bad = AudioOptions{}; bad.proceduralMode430QScale = 5.0;
        check(rejected(bad), "reject excessive procedural 430 Hz Q scale");
        bad = AudioOptions{}; bad.mechanicalLayerGain = -1.0;
        check(rejected(bad), "reject negative mechanical layer gain");
        bad = AudioOptions{}; bad.intakeLayerGain = std::numeric_limits<double>::infinity();
        check(rejected(bad), "reject non-finite intake layer gain");
        bad = AudioOptions{}; bad.turbulenceLayerGain = -0.1;
        check(rejected(bad), "reject negative turbulence layer gain");
        bad = AudioOptions{}; bad.valveSeatGain = -0.1;
        check(rejected(bad), "reject negative valve-seat gain");
        const auto defaults = audioDefaultOptions();
        check(defaults.agcCorrectionWeight == 1.0
              && defaults.agcBaseGain == defaultExhaustStaticGain
              && defaults.proceduralMode430GainDb == 0.0
              && defaults.proceduralMode430QScale == 1.0
              && defaults.mechanicalLayerGain == 1.0
              && defaults.intakeLayerGain == 1.0
              && defaults.turbulenceLayerGain == 1.0
              && defaults.valveSeatGain == 1.0
              && !defaults.loadDependentIntakeMix && !defaults.loadDependentMechanicalMix
              && !defaults.shutdownTail,
              "fidelity experiment options default to neutral values");
    }
    // Deterministic synthetic render helper with optional stem capture.
    auto runSynthetic = [&](const AudioOptions& options, double pressure, int frames,
                            std::function<void(EngineState&, int)> mutate = {},
                            AudioStemFrames* stems = nullptr, int* frameCount = nullptr) {
        Acoustics mixer(v8, 48000, 1.65, 0.0, options);
        EngineState state = makeState(4000.0, dt48);
        state.engineFlagsValid = true;
        state.ignitionOn = true;
        state.running = true;
        state.fuelEnabled = true;
        std::vector<AudioFrame> output;
        output.reserve(static_cast<std::size_t>(frames));
        double peak = 0.0, squares = 0.0;
        int measured = 0;
        for (int i = 0; i < frames; ++i) {
            if (mutate) mutate(state, i);
            for (int c = 0; c < state.cylinderCount; ++c)
                state.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                    pressure * std::sin(2.0 * pi * 100.0 * state.time + 0.5 * c);
            const auto result = mixer.update(state, AudioMix{true, true, true, true}, stems);
            for (int f = 0; f < result.count; ++f) {
                const auto frame = result.values[f];
                output.push_back(frame);
                if (i >= frames / 2) {
                    peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                    squares += 0.5 * (frame.left * frame.left + frame.right * frame.right);
                    ++measured;
                }
            }
            state.time += dt48;
            state.angle = wrap(state.angle + state.omega * dt48, cycle);
        }
        const double rms = measured > 0 ? std::sqrt(squares / measured) : 0.0;
        if (frameCount) *frameCount = static_cast<int>(output.size());
        return std::tuple<std::vector<AudioFrame>, double, double>{std::move(output), peak, rms};
    };
    // Stage 1 dynamics: legacy AGC correction weighting and common base gain.
    {
        const AudioOptions standard = audioCandidateOptions();
        const auto [stdFrames, stdPeak, stdRms] = runSynthetic(standard, 3000.0, 2400);
        const auto [repeatFrames, repeatPeak, repeatRms] = runSynthetic(standard, 3000.0, 2400);
        bool bitIdentical = stdFrames.size() == repeatFrames.size();
        if (bitIdentical)
            for (std::size_t i = 0; i < stdFrames.size(); ++i)
                bitIdentical = bitIdentical && stdFrames[i].left == repeatFrames[i].left
                                                   && stdFrames[i].right == repeatFrames[i].right;
        check(bitIdentical && stdPeak == repeatPeak && stdRms == repeatRms,
              "fidelity stage deterministic repeat");
        // Weight 1 ignores agcBaseGain bit-exactly; weight 0 matches fixed gain.
        AudioOptions weightOneA = standard;
        weightOneA.agcBaseGain = 0.013;
        AudioOptions weightOneB = standard;
        weightOneB.agcBaseGain = 0.05;
        const auto resultA = runSynthetic(weightOneA, 3000.0, 1200);
        const auto resultB = runSynthetic(weightOneB, 3000.0, 1200);
        const auto& framesA = std::get<0>(resultA);
        const auto& framesB = std::get<0>(resultB);
        const double rmsA = std::get<2>(resultA), rmsB = std::get<2>(resultB);
        bool oneIgnoredBase = std::abs(rmsA - rmsB) < 1e-15;
        if (oneIgnoredBase)
            for (std::size_t i = 0; i < framesA.size(); ++i)
                oneIgnoredBase = oneIgnoredBase && framesA[i].left == framesB[i].left
                                                     && framesA[i].right == framesB[i].right;
        check(oneIgnoredBase, "AGC weight 1 is independent of common base gain");
        AudioOptions zeroWeight;
        zeroWeight.agcCorrectionWeight = 0.0;
        zeroWeight.agcBaseGain = 0.02;
        AudioOptions fixedBase;
        fixedBase.mastering = MasteringMode::fixedGain;
        fixedBase.exhaustStaticGain = 0.02;
        const auto zeroResult = runSynthetic(zeroWeight, 3000.0, 1200);
        const auto fixedResult = runSynthetic(fixedBase, 3000.0, 1200);
        const auto& zeroFrames = std::get<0>(zeroResult);
        const auto& fixedFrames = std::get<0>(fixedResult);
        const double zeroRms = std::get<2>(zeroResult), fixedRms = std::get<2>(fixedResult);
        bool zeroMatchesFixed = zeroFrames.size() == fixedFrames.size();
        if (zeroMatchesFixed)
            for (std::size_t i = 0; i < zeroFrames.size(); ++i)
                zeroMatchesFixed = zeroMatchesFixed && zeroFrames[i].left == fixedFrames[i].left
                                                       && zeroFrames[i].right == fixedFrames[i].right;
        check(zeroMatchesFixed && zeroRms > 0.0 && fixedRms > 0.0,
              "AGC weight 0 equals calibrated fixed base gain");
        // Amplitude-step transfer ratio increases as the AGC correction weight
        // decreases (partial restoration of physical level dynamics).
        auto stepRatioDb = [&](double weight) {
            AudioOptions options = standard;
            options.agcCorrectionWeight = weight;
            const auto low = runSynthetic(options, 3000.0, 4800);
            const auto high = runSynthetic(options, 6000.0, 4800);
            return 20.0 * std::log10(std::max(1e-12, std::get<2>(high))
                                    / std::max(1e-12, std::get<2>(low)));
        };
        const double ratio100 = stepRatioDb(1.0);
        const double ratio75 = stepRatioDb(0.75);
        const double ratio50 = stepRatioDb(0.50);
        const double ratio25 = stepRatioDb(0.25);
        const double ratio0 = stepRatioDb(0.0);
        metric("AGC weight 1.0 amplitude step ratio dB", ratio100);
        metric("AGC weight 0.75 amplitude step ratio dB", ratio75);
        metric("AGC weight 0.5 amplitude step ratio dB", ratio50);
        metric("AGC weight 0.25 amplitude step ratio dB", ratio25);
        metric("AGC weight 0.0 amplitude step ratio dB", ratio0);
        check(ratio100 < ratio75 && ratio75 < ratio50 && ratio50 < ratio25 && ratio25 < ratio0,
              "AGC correction weight scales level dynamics monotonically");
        check(std::abs(ratio0 - 6.0206) < 0.2 && std::abs(ratio50 - 3.0103) < 0.7,
              "AGC correction weighting follows dB base-gain interpolation");
        // Safety limiter bounds overload for every dynamics variant.
        for (const double weight : {1.0, 0.75, 0.5, 0.25, 0.0}) {
            AudioOptions options = standard;
            options.agcCorrectionWeight = weight;
            const auto overload = runSynthetic(options, 1.0e8, 2400);
            const double peak = std::get<1>(overload);
            check(std::isfinite(peak) && peak < 0.98, "AGC weighting soft limiter bounds overload");
            metric(weight == 0.25 ? "AGC weight 0.25 overload peak" : "AGC variant overload peak", peak);
        }
    }
    // Stage 1 resonance trial: opt-in procedural 430 Hz mode gain/Q.
    {
        AudioOptions standard = audioCandidateOptions();
        AudioOptions modalGain = standard;
        modalGain.proceduralMode430GainDb = -6.0;
        AudioOptions modalQ = standard;
        modalQ.proceduralMode430QScale = 0.75;
        const auto [stdFrames, stdPeak, stdRms] = runSynthetic(standard, 3000.0, 1200);
        const auto [gainFrames, gainPeak, gainRms] = runSynthetic(modalGain, 3000.0, 1200);
        const auto gainResult2 = runSynthetic(modalGain, 3000.0, 1200);
        const auto& gainFrames2 = std::get<0>(gainResult2);
        const auto [qFrames, qPeak, qRms] = runSynthetic(modalQ, 3000.0, 1200);
        bool changedGain = false, deterministic = gainFrames.size() == gainFrames2.size();
        if (deterministic) {
            for (std::size_t i = 0; i < gainFrames.size(); ++i) {
                deterministic = deterministic && gainFrames[i].left == gainFrames2[i].left
                                                && gainFrames[i].right == gainFrames2[i].right;
                changedGain = changedGain || gainFrames[i].left != stdFrames[i].left
                                            || gainFrames[i].right != stdFrames[i].right;
            }
        }
        bool changedQ = qFrames.size() == stdFrames.size();
        bool qDifferent = false;
        if (changedQ)
            for (std::size_t i = 0; i < qFrames.size(); ++i)
                qDifferent = qDifferent || (qFrames[i].left != stdFrames[i].left
                                            || qFrames[i].right != stdFrames[i].right);
        changedQ = changedQ && qDifferent;
        check(deterministic && changedGain && changedQ && stdPeak < 1.0 && gainPeak < 1.0 && qPeak < 1.0
              && stdRms > 0.0 && gainRms > 0.0 && qRms > 0.0,
              "procedural 430 Hz modal trial options are deterministic and bounded");
        // Default neutral modal fields stay bit-identical to the current standard.
        AudioOptions neutral = standard;
        neutral.proceduralMode430GainDb = 0.0;
        neutral.proceduralMode430QScale = 1.0;
        const auto neutralResult = runSynthetic(neutral, 3000.0, 1200);
        const auto& neutralFrames = std::get<0>(neutralResult);
        const double neutralRms = std::get<2>(neutralResult);
        bool neutralSame = neutralFrames.size() == stdFrames.size();
        if (neutralSame)
            for (std::size_t i = 0; i < neutralFrames.size(); ++i)
                neutralSame = neutralSame && neutralFrames[i].left == stdFrames[i].left
                                            && neutralFrames[i].right == stdFrames[i].right;
        check(neutralSame && neutralRms == stdRms, "neutral modal trial options preserve standard output");
    }
    // Stage 2 layer gains, valve-seat control and independent load mix.
    {
        AudioOptions base;
        base.mastering = MasteringMode::raw;
        base.exhaustIr = ExhaustIrMode::dry;
        base.exhaustStaticGain = 0.013;
        base.intakeNoiseGain = 0.0025;
        auto layerRms = [&](const AudioOptions& options, AudioMix mix, double rpm,
                            std::function<void(EngineState&, int)> mutate) {
            Acoustics mixer(v8, 48000, 1.65, 0.0, options);
            EngineState state = makeState(rpm, dt48);
            state.engineFlagsValid = true;
            state.ignitionOn = true;
            state.running = true;
            double squares = 0.0;
            int count = 0;
            for (int i = 0; i < 2400; ++i) {
                if (mutate) mutate(state, i);
                const auto result = mixer.update(state, mix);
                for (int f = 0; f < result.count; ++f) {
                    if (i >= 1200) {
                        squares += 0.5 * (result.values[f].left * result.values[f].left
                                        + result.values[f].right * result.values[f].right);
                        ++count;
                    }
                }
                state.time += dt48;
                state.angle = wrap(state.angle + state.omega * dt48, cycle);
            }
            return count > 0 ? std::sqrt(squares / count) : 0.0;
        };
        const auto mechanicalForcing = [](EngineState& state, int i) {
            state.mechanicalForce = 20.0 * std::sin(2.0 * pi * 400.0 * state.time)
                                  + ((i % 200 == 0) ? 50.0 : 0.0);
            state.valveSeatVelocity = (i % 200 == 0) ? 25.0 : 0.0;
        };
        AudioOptions mechDouble = base;
        mechDouble.mechanicalLayerGain = 2.0;
        const double mechBase = layerRms(base, AudioMix{false, false, true, false}, 4000.0, mechanicalForcing);
        const double mechTwice = layerRms(mechDouble, AudioMix{false, false, true, false}, 4000.0, mechanicalForcing);
        metric("mechanical layer gain 2x RMS ratio", mechTwice / std::max(1e-30, mechBase));
        check(mechBase > 0.0 && std::abs(mechTwice / std::max(1e-30, mechBase) - 2.0) < 0.02,
              "mechanical layer gain scales mechanical solo linearly");
        AudioOptions noValveSeat = base;
        noValveSeat.valveSeatGain = 0.0;
        const double mechNoSeat = layerRms(noValveSeat, AudioMix{false, false, true, false},
                                           4000.0, mechanicalForcing);
        check(mechNoSeat != mechBase && mechNoSeat > 0.0,
              "valve-seat gain isolates seat impulse contribution");
        const auto intakeForcing = [](EngineState& state, int) {
            state.inletFlow[0] = state.inletFlow[1] = 0.01 * std::sin(2.0 * pi * 137.0 * state.time);
            state.inletVelocity[0] = state.inletVelocity[1] = 10.0;
        };
        AudioOptions intakeDouble = base;
        intakeDouble.intakeLayerGain = 2.0;
        const double intakeBase = layerRms(base, AudioMix{false, true, false, false}, 4000.0, intakeForcing);
        const double intakeTwice = layerRms(intakeDouble, AudioMix{false, true, false, false}, 4000.0, intakeForcing);
        metric("intake layer gain 2x RMS ratio", intakeTwice / std::max(1e-30, intakeBase));
        check(intakeBase > 0.0 && std::abs(intakeTwice / std::max(1e-30, intakeBase) - 2.0) < 0.02,
              "intake layer gain scales intake solo linearly");
        AudioOptions turbulenceDouble = base;
        turbulenceDouble.turbulenceLayerGain = 2.0;
        const auto turbulenceForcing = [](EngineState& state, int) {
            state.inletVelocity[0] = state.inletVelocity[1] = 10.0;
        };
        const double turbulenceBase = layerRms(base, AudioMix{false, false, false, true},
                                               4000.0, turbulenceForcing);
        const double turbulenceTwice = layerRms(turbulenceDouble, AudioMix{false, false, false, true},
                                                4000.0, turbulenceForcing);
        metric("turbulence layer gain 2x RMS ratio", turbulenceTwice / std::max(1e-30, turbulenceBase));
        check(turbulenceBase > 0.0
              && std::abs(turbulenceTwice / std::max(1e-30, turbulenceBase) - 2.0) < 0.02,
              "turbulence layer gain scales turbulence solo linearly");
        // Valve-seat-only would require a structural layer; mechanicalLayerGain=0
        // mutes the structural output entirely.
        AudioOptions mechMute = base;
        mechMute.mechanicalLayerGain = 0.0;
        const double mechSilent = layerRms(mechMute, AudioMix{false, false, true, false},
                                           4000.0, mechanicalForcing);
        check(mechSilent == 0.0, "zero mechanical layer gain mutes structural layer");
        // Independent load-dependent layer mixes with legacy flow noise.
        auto layerGainsAtPedal = [&](double pedal, const AudioOptions& options) {
            Acoustics mixer(v8, 48000, 1.65, 0.0, options);
            EngineState state = makeState(4000.0, dt48);
            state.pedal = pedal;
            state.throttle = pedal;
            for (int i = 0; i < 4800; ++i) {
                (void)mixer.update(state, AudioMix{false, true, true, false});
                state.time += dt48;
            }
            return mixer.diagnostics().layerGain;
        };
        AudioOptions intakeMix = audioCandidateOptions();
        intakeMix.loadDependentIntakeMix = true;
        AudioOptions mechanicalMix = audioCandidateOptions();
        mechanicalMix.loadDependentMechanicalMix = true;
        const auto lowIntake = layerGainsAtPedal(0.0, intakeMix);
        const auto highIntake = layerGainsAtPedal(1.0, intakeMix);
        const auto lowMechanical = layerGainsAtPedal(0.0, mechanicalMix);
        const auto highMechanical = layerGainsAtPedal(1.0, mechanicalMix);
        metric("independent intake load-mix low gain", lowIntake[1]);
        metric("independent intake load-mix high gain", highIntake[1]);
        metric("independent mechanical load-mix low gain", lowMechanical[2]);
        metric("independent mechanical load-mix high gain", highMechanical[2]);
        check(std::abs(lowIntake[1] - 0.35) < 0.01 && std::abs(highIntake[1] - 1.0) < 0.01
              && std::abs(lowIntake[2] - 1.0) < 0.01,
              "independent intake load mix follows pedal with legacy noise");
        check(std::abs(lowMechanical[2] - 0.75) < 0.01 && std::abs(highMechanical[2] - 1.0) < 0.01
              && std::abs(lowMechanical[1] - 1.0) < 0.01,
              "independent mechanical load mix follows pedal with legacy noise");
        AudioOptions legacyMix = audioCandidateOptions();
        legacyMix.loadDependentMix = true; // still inert without state-driven noise
        const auto legacyLow = layerGainsAtPedal(0.0, legacyMix);
        check(std::abs(legacyLow[1] - 1.0) < 0.01 && std::abs(legacyLow[2] - 1.0) < 0.01,
              "legacy load-mix coupling remains unchanged without state noise");
    }
    // Stage 1 stem capture and Stage 3 shutdown tail.
    {
        AudioOptions standard = audioCandidateOptions();
        Acoustics withStems(v8, 48000, 1.65, 0.0, standard);
        Acoustics plain(v8, 48000, 1.65, 0.0, standard);
        EngineState state = makeState(4000.0, dt48);
        state.engineFlagsValid = true;
        state.ignitionOn = state.running = state.fuelEnabled = true;
        EngineState plainState = state;
        AudioStemFrames stems;
        bool sameOutput = true, finalMatches = true;
        double maxRaw = 0, maxPre = 0, maxPost = 0, maxMastered = 0, maxBase = 0;
        std::size_t frameTotal = 0;
        for (int i = 0; i < 1200; ++i) {
            for (int c = 0; c < state.cylinderCount; ++c) {
                state.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                    3000.0 * std::sin(2.0 * pi * 100.0 * state.time + 0.5 * c);
                plainState.exhaustRunnerPressure[static_cast<std::size_t>(c)] =
                    state.exhaustRunnerPressure[static_cast<std::size_t>(c)];
            }
            const double mechanicalForce = 50.0 * std::sin(2.0 * pi * 400.0 * state.time);
            state.mechanicalForce = plainState.mechanicalForce = mechanicalForce;
            const auto withResult = withStems.update(state, AudioMix{true, true, true, true}, &stems);
            const auto plainResult = plain.update(plainState, AudioMix{true, true, true, true});
            sameOutput = sameOutput && withResult.count == plainResult.count;
            for (int f = 0; f < withResult.count && f < plainResult.count; ++f) {
                const auto a = withResult.values[static_cast<std::size_t>(f)];
                const auto b = plainResult.values[static_cast<std::size_t>(f)];
                sameOutput = sameOutput && a.left == b.left && a.right == b.right;
                finalMatches = finalMatches && stems.finalMix[static_cast<std::size_t>(f)].left == a.left
                                             && stems.finalMix[static_cast<std::size_t>(f)].right == a.right;
                const auto index = static_cast<std::size_t>(f);
                maxRaw = std::max({maxRaw, std::abs(double(stems.rawSource[index].left)),
                                   std::abs(double(stems.rawSource[index].right))});
                maxPre = std::max({maxPre, std::abs(double(stems.preIr[index].left)),
                                   std::abs(double(stems.preIr[index].right))});
                maxPost = std::max({maxPost, std::abs(double(stems.postIr[index].left)),
                                    std::abs(double(stems.postIr[index].right))});
                maxMastered = std::max({maxMastered, std::abs(double(stems.postMastering[index].left)),
                                        std::abs(double(stems.postMastering[index].right))});
                maxBase = std::max({maxBase, std::abs(double(stems.baseMix[index].left)),
                                    std::abs(double(stems.baseMix[index].right))});
                ++frameTotal;
            }
            state.time += dt48;
            plainState.time += dt48;
            state.angle = wrap(state.angle + state.omega * dt48, cycle);
            plainState.angle = state.angle;
        }
        check(sameOutput && frameTotal > 0, "stem capture does not alter final audio");
        check(finalMatches && maxRaw > 0.0 && maxPre > 0.0 && maxPost > 0.0 && maxMastered > 0.0
              && maxBase > 0.0,
              "stem capture exposes finite stage/layer signals");
        // Shutdown tail: opt-in slower smooth gate release through spin-down.
        auto runShutdown = [&](const AudioOptions& options) {
            Acoustics mixer(v8, 48000, 1.65, 0.0, options);
            EngineState state = makeState(900.0, dt48);
            state.engineFlagsValid = true;
            state.ignitionOn = true;
            state.running = true;
            state.fuelEnabled = true;
            double maxGateDelta = 0.0, peak = 0.0;
            double gateAt1p9 = 0.0, gateAt2p5 = 0.0, gateEnd = 0.0;
            double tailEnergy = 0.0;
            int tailFrames = 0;
            const int totalFrames = 4 * 48000;
            for (int i = 0; i < totalFrames; ++i) {
                const double t = i * dt48;
                if (t >= 1.0) {
                    state.ignitionOn = false;
                    state.running = false;
                    state.fuelEnabled = false;
                    const double rpm = std::max(0.0, 900.0 * (1.0 - (t - 1.0) / 0.5));
                    state.omega = rpm * 2.0 * pi / 60.0;
                }
                state.exhaustRunnerPressure[0] = 1.0e4 * std::sin(20.0 * state.angle);
                state.exhaustRunnerPressure[1] = 1.0e4 * std::sin(20.0 * state.angle + 0.7);
                state.time = (i + 1) * dt48;
                const double before = mixer.startupGateGain();
                const auto result = mixer.update(state, AudioMix{true, true, true, false});
                if (i > 0)
                    maxGateDelta = std::max(maxGateDelta, std::abs(mixer.startupGateGain() - before));
                for (int f = 0; f < result.count; ++f) {
                    peak = std::max({peak, double(std::abs(result.values[f].left)),
                                     double(std::abs(result.values[f].right))});
                    if (t >= 1.55 && t < 2.6) {
                        tailEnergy += 0.5 * (result.values[f].left * result.values[f].left
                                           + result.values[f].right * result.values[f].right);
                        ++tailFrames;
                    }
                }
                if (std::abs(t - 1.9) < dt48 * 0.5) gateAt1p9 = mixer.startupGateGain();
                if (std::abs(t - 2.5) < dt48 * 0.5) gateAt2p5 = mixer.startupGateGain();
                if (i == totalFrames - 1) gateEnd = mixer.startupGateGain();
                state.angle = wrap(state.angle + state.omega * dt48, cycle);
            }
            return std::tuple<double, double, double, double, double, double>{
                maxGateDelta, peak, gateAt1p9, gateAt2p5, gateEnd,
                tailFrames > 0 ? std::sqrt(tailEnergy / tailFrames) : 0.0};
        };
        AudioOptions tail = standard;
        tail.shutdownTail = true;
        const auto [deltaDefault, peakDefault, g19Default, g25Default, gEndDefault, tailDefault] =
            runShutdown(standard);
        const auto [deltaTail, peakTail, g19Tail, g25Tail, gEndTail, tailTail] =
            runShutdown(tail);
        metric("shutdown tail gate at 1.9 s", g19Tail);
        metric("shutdown default gate at 1.9 s", g19Default);
        metric("shutdown tail gate at 2.5 s", g25Tail);
        metric("shutdown default gate at 2.5 s", g25Default);
        metric("shutdown tail RMS 1.55-2.6 s", tailTail);
        metric("shutdown default RMS 1.55-2.6 s", tailDefault);
        check(deltaDefault <= 0.01 && deltaTail <= 0.01 && peakDefault < 1.0 && peakTail < 1.0,
              "shutdown tail gate stays continuous and bounded");
        check(g19Tail > g19Default && g19Tail > 0.05 && tailTail > tailDefault
              && gEndTail <= 1e-6 && gEndDefault <= 1e-6,
              "opt-in shutdown tail extends smooth release without changing default");
        // Repeat determinism for the tail option.
        const auto [deltaTail2, peakTail2, g19Tail2, g25Tail2, gEndTail2, tailTail2] = runShutdown(tail);
        check(deltaTail == deltaTail2 && peakTail == peakTail2 && g19Tail == g19Tail2
              && g25Tail == g25Tail2 && gEndTail == gEndTail2 && tailTail == tailTail2,
              "shutdown tail repeat deterministic");
    }
}

void audioPhaseACandidates(const std::filesystem::path& configDir) {
    const auto v8 = loadConfig(configDir / "v8.json");
    const auto inline4 = loadConfig(configDir / "inline4.json");
    const auto inline6 = loadConfig(configDir / "inline6.json");
    const auto boxer6 = loadConfig(configDir / "boxer6.json");
    constexpr double dt48 = 1.0 / 48000.0;
    auto makeState = [](double rpm, double time, int cylinders) {
        EngineState state;
        state.cylinderCount = cylinders;
        for (int i = 0; i < cylinders; ++i)
            state.cylinderBank[static_cast<std::size_t>(i)] = (cylinders <= 4) ? 0 : (i < cylinders / 2 ? 0 : 1);
        state.exhaustRunnerLength = 0.48;
        state.exhaustTailLength = 1.24;
        state.exhaustOutletRadius = 0.031;
        state.omega = rpm * 2.0 * pi / 60.0;
        state.time = time;
        return state;
    };
    // Option validation/rejection and preset composition.
    {
        const auto rejected = [](const AudioOptions& options) {
            try { validateAudioOptions(options); } catch (const std::invalid_argument&) { return true; }
            return false;
        };
        AudioOptions bad;
        bad.exhaustAttackGain = -0.1;
        check(rejected(bad), "reject negative attack detail gain");
        bad = AudioOptions{}; bad.exhaustAttackGain = 65.0;
        check(rejected(bad), "reject excessive attack detail gain");
        bad = AudioOptions{}; bad.exhaustAttackGain = std::numeric_limits<double>::quiet_NaN();
        check(rejected(bad), "reject NaN attack detail gain");
        AudioOptions maximumAttack;
        maximumAttack.exhaustAttackGain = 64.0;
        bool acceptedMaximum = true;
        try { validateAudioOptions(maximumAttack); } catch (...) { acceptedMaximum = false; }
        check(acceptedMaximum, "accept bounded maximum attack detail gain");
        const auto defaults = audioDefaultOptions();
        check(defaults.exhaustAttackGain == 0.0 && !defaults.agcLimiterStabilize
              && defaults.proceduralMode430GainDb == 0.0
              && defaults.proceduralMode430QScale == 1.0
              && defaults.agcCorrectionWeight == 1.0
              && defaults.startupGate == StartupGateMode::stateMachine
              && defaults.propagation == PropagationMode::pathResolved
              && defaults.mastering == MasteringMode::legacy
              && defaults.flowNoise == FlowNoiseMode::legacy
              && defaults.exhaustSource == ExhaustSource::runner
              && defaults.exhaustIr == ExhaustIrMode::procedural,
              "Phase A options default to neutral values");
        const auto resonance = audioCandidateResonanceOptions();
        check(resonance.proceduralMode430GainDb == candidateResonanceMode430GainDb
              && resonance.proceduralMode430QScale == candidateResonanceMode430QScale
              && resonance.exhaustAttackGain == 0.0 && !resonance.agcLimiterStabilize
              && resonance.agcCorrectionWeight == 1.0
              && resonance.startupGate == defaults.startupGate
              && resonance.propagation == defaults.propagation
              && resonance.mastering == defaults.mastering
              && resonance.exhaustIr == defaults.exhaustIr,
              "resonance candidate composes only the 430 Hz modal balance controls");
        const auto attack = audioCandidateAttackOptions();
        check(attack.exhaustAttackGain == candidateAttackGain
              && attack.proceduralMode430GainDb == 0.0
              && !attack.agcLimiterStabilize && attack.agcCorrectionWeight == 1.0
              && attack.startupGate == defaults.startupGate
              && attack.propagation == defaults.propagation
              && attack.mastering == defaults.mastering,
              "attack candidate composes only the firing-event detail layer");
        const auto dynamics = audioCandidateDynamicsOptions();
        check(dynamics.agcCorrectionWeight == candidateDynamicsAgcWeight
              && dynamics.agcLimiterStabilize
              && dynamics.exhaustAttackGain == 0.0
              && dynamics.proceduralMode430GainDb == 0.0
              && dynamics.mastering == defaults.mastering
              && dynamics.startupGate == defaults.startupGate,
              "dynamics candidate composes weighted AGC with limiter stabilization");
    }
    // Synthetic deterministic render helper for the Phase A candidates.
    struct RenderResult {
        std::vector<AudioFrame> frames;
        double peak{};
        double rms{};
        double hfRatio{};
        AudioDiagnostics diagnostics;
    };
    auto runAudio = [&](const EngineConfig& cfg, const AudioOptions& options, int frames, int cylinders,
                        bool burningEvents, double pressureScale = 1.0, bool limiterActive = false) {
        Acoustics mixer(cfg, 48000, 1.65, 0.0, options);
        EngineState state = makeState(4000.0, dt48, cylinders);
        state.engineFlagsValid = true;
        state.ignitionOn = true;
        state.running = true;
        state.fuelEnabled = true;
        state.pedal = 0.55;
        state.throttle = 0.55;
        RenderResult result;
        result.frames.reserve(static_cast<std::size_t>(frames));
        double peak = 0.0, squares = 0.0, hfEnergy = 0.0, totalEnergy = 0.0;
        int measured = 0;
        double previousMono = 0.0;
        bool hasPrevious = false;
        for (int i = 0; i < frames; ++i) {
            for (int c = 0; c < cylinders; ++c) {
                const double phaseValue = 0.5 * c;
                state.exhaustRunnerPressure[static_cast<std::size_t>(c)] = pressureScale * (
                    1800.0 * std::sin(2.0 * pi * 100.0 * state.time + phaseValue)
                    + 1200.0 * std::sin(2.0 * pi * 400.0 * state.time + 1.5 * phaseValue)
                    + 800.0 * std::sin(2.0 * pi * 1200.0 * state.time + 0.5 * phaseValue));
            }
            if (burningEvents) {
                for (int c = 0; c < cylinders; ++c) {
                    const int offset = c * 17;
                    state.cylinderBurning[static_cast<std::size_t>(c)] = ((i + offset) % 240) < 24;
                }
            }
            state.limiter = limiterActive;
            const auto output = mixer.update(state, AudioMix{true, true, true, true});
            for (int f = 0; f < output.count; ++f) {
                const auto& frame = output.values[static_cast<std::size_t>(f)];
                result.frames.push_back(frame);
                if (i >= frames / 2) {
                    peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                    squares += 0.5 * (frame.left * frame.left + frame.right * frame.right);
                    ++measured;
                    const double mono = 0.5 * (frame.left + frame.right);
                    if (hasPrevious) {
                        const double diff = mono - previousMono;
                        hfEnergy += diff * diff;
                        totalEnergy += mono * mono;
                    }
                    previousMono = mono;
                    hasPrevious = true;
                }
            }
            state.time += dt48;
            state.angle = wrap(state.angle + state.omega * dt48, cycle);
        }
        result.peak = peak;
        result.rms = measured > 0 ? std::sqrt(squares / measured) : 0.0;
        result.hfRatio = hfEnergy / std::max(1e-30, totalEnergy);
        result.diagnostics = mixer.diagnostics();
        return result;
    };
    const auto sameFrames = [](const std::vector<AudioFrame>& a, const std::vector<AudioFrame>& b) {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i)
            if (a[i].left != b[i].left || a[i].right != b[i].right) return false;
        return true;
    };
    // Default preset equals the low-level candidate options and preserves the
    // approved standard chain bit-for-bit (neutral Phase A fields).
    {
        const auto standard = audioCandidateOptions();
        const auto neutral = audioDefaultOptions();
        const auto first = runAudio(v8, standard, 1200, 8, true);
        const auto second = runAudio(v8, neutral, 1200, 8, true);
        check(sameFrames(first.frames, second.frames)
              && first.peak == second.peak && first.rms == second.rms,
              "default audio remains bit-identical with neutral Phase A options");
        AudioOptions attackOff = neutral;
        attackOff.exhaustAttackGain = 0.0;
        const auto third = runAudio(v8, attackOff, 1200, 8, true);
        check(sameFrames(first.frames, third.frames),
              "zero attack detail gain is bit-identical to default");
    }
    // Resonance candidate: deterministic, distinct and bounded.
    {
        const auto standard = audioCandidateOptions();
        const auto candidate = audioCandidateResonanceOptions();
        const auto baseRun = runAudio(v8, standard, 1200, 8, false);
        const auto first = runAudio(v8, candidate, 1200, 8, false);
        const auto second = runAudio(v8, candidate, 1200, 8, false);
        bool changed = false;
        if (first.frames.size() == baseRun.frames.size()) {
            for (std::size_t i = 0; i < first.frames.size(); ++i)
                changed = changed || first.frames[i].left != baseRun.frames[i].left
                                    || first.frames[i].right != baseRun.frames[i].right;
        }
        check(changed && sameFrames(first.frames, second.frames)
              && std::isfinite(first.peak) && first.peak < 1.0 && first.rms > 0.0,
              "resonance candidate is deterministic, distinct and bounded");
    }
    // Attack candidate: firing-event detail adds deterministic bounded high
    // frequency energy that scales with the gain, and stays silent without events.
    {
        const auto standard = audioCandidateOptions();
        const auto baseRun = runAudio(v8, standard, 2400, 8, true);
        const auto candidate = audioCandidateAttackOptions();
        const auto first = runAudio(v8, candidate, 2400, 8, true);
        const auto second = runAudio(v8, candidate, 2400, 8, true);
        bool changed = false;
        if (first.frames.size() == baseRun.frames.size()) {
            for (std::size_t i = 0; i < first.frames.size(); ++i)
                changed = changed || first.frames[i].left != baseRun.frames[i].left
                                    || first.frames[i].right != baseRun.frames[i].right;
        }
        metric("attack candidate events", double(first.diagnostics.attackEvents));
        metric("attack candidate hf ratio", first.hfRatio);
        metric("default hf ratio", baseRun.hfRatio);
        metric("attack candidate peak", first.peak);
        check(changed && sameFrames(first.frames, second.frames)
              && first.diagnostics.attackEvents > 0 && first.diagnostics.attackRms > 0.0
              && std::isfinite(first.peak) && first.peak < 1.0
              && first.hfRatio > baseRun.hfRatio,
              "attack candidate adds deterministic bounded firing-event detail");
        AudioOptions low = candidate;
        low.exhaustAttackGain = 4.0;
        AudioOptions high = candidate;
        high.exhaustAttackGain = 8.0;
        const auto lowRun = runAudio(v8, low, 2400, 8, true);
        const auto highRun = runAudio(v8, high, 2400, 8, true);
        check(lowRun.diagnostics.attackRms > 0.0
              && highRun.diagnostics.attackRms > lowRun.diagnostics.attackRms
              && highRun.hfRatio > lowRun.hfRatio
              && highRun.peak < 1.0,
              "attack detail level scales monotonically with its gain");
        const auto noEvents = runAudio(v8, candidate, 1200, 8, false);
        check(noEvents.diagnostics.attackEvents == 0 && noEvents.diagnostics.attackRms == 0.0
              && sameFrames(noEvents.frames, runAudio(v8, standard, 1200, 8, false).frames),
              "attack detail stays silent without firing events");
        // All engine topologies accept the attack candidate and stay bounded.
        for (const auto& [config, cylinders] : std::array<std::pair<EngineConfig, int>, 4>{
                 std::pair{v8, 8}, std::pair{inline4, 4}, std::pair{inline6, 6}, std::pair{boxer6, 6}}) {
            const auto result = runAudio(config, candidate, 1200, cylinders, true);
            check(std::isfinite(result.peak) && result.peak > 0.0 && result.peak < 1.0
                  && result.diagnostics.attackEvents > 0 && result.diagnostics.finite,
                  "attack candidate works across engine topologies");
        }
    }
    // Dynamics candidate: limiter stabilization is inert without the limiter,
    // converges toward legacy correction under sustained limiter activity, and
    // remains bounded; all candidates bound an overload.
    {
        const auto candidate = audioCandidateDynamicsOptions();
        AudioOptions plain = audioCandidateOptions();
        plain.agcCorrectionWeight = candidateDynamicsAgcWeight;
        const auto plainRun = runAudio(v8, plain, 1200, 8, false);
        const auto candidateRun = runAudio(v8, candidate, 1200, 8, false);
        check(sameFrames(plainRun.frames, candidateRun.frames)
              && candidateRun.diagnostics.effectiveAgcWeight == candidateDynamicsAgcWeight,
              "limiter stabilization is inert while the limiter is inactive");
        const auto stabilized = runAudio(v8, candidate, 24000, 8, false, 1.0, true);
        const auto plainLimiter = runAudio(v8, plain, 24000, 8, false, 1.0, true);
        bool differs = false;
        for (std::size_t i = 0; i < stabilized.frames.size() && i < plainLimiter.frames.size(); ++i)
            differs = differs || stabilized.frames[i].left != plainLimiter.frames[i].left
                                || stabilized.frames[i].right != plainLimiter.frames[i].right;
        metric("dynamics stabilized effective AGC weight", stabilized.diagnostics.effectiveAgcWeight);
        check(differs && stabilized.diagnostics.effectiveAgcWeight > 0.9
              && stabilized.diagnostics.effectiveAgcWeight <= 1.0
              && std::isfinite(stabilized.peak) && stabilized.peak < 1.0,
              "limiter stabilization blends toward legacy AGC under sustained limiter activity");
        const auto repeat = runAudio(v8, candidate, 24000, 8, false, 1.0, true);
        check(sameFrames(stabilized.frames, repeat.frames),
              "dynamics limiter stabilization is deterministic");
        for (const auto& options : {audioCandidateResonanceOptions(), audioCandidateAttackOptions(),
                                    audioCandidateDynamicsOptions()}) {
            const auto overload = runAudio(v8, options, 600, 8, true, 1.0e6);
            check(std::isfinite(overload.peak) && overload.peak < 0.98
                  && overload.diagnostics.finite,
                  "Phase A candidate soft limiter bounds overload");
        }
    }
}

void audioPhaseBGentleCandidates(const std::filesystem::path& configDir) {
    const auto v8 = loadConfig(configDir / "v8.json");
    const auto inline4 = loadConfig(configDir / "inline4.json");
    const auto inline6 = loadConfig(configDir / "inline6.json");
    const auto boxer6 = loadConfig(configDir / "boxer6.json");
    constexpr double dt48 = 1.0 / 48000.0;
    auto makeState = [](double rpm, double time, int cylinders) {
        EngineState state;
        state.cylinderCount = cylinders;
        for (int i = 0; i < cylinders; ++i)
            state.cylinderBank[static_cast<std::size_t>(i)] = (cylinders <= 4) ? 0 : (i < cylinders / 2 ? 0 : 1);
        state.exhaustRunnerLength = 0.48;
        state.exhaustTailLength = 1.24;
        state.exhaustOutletRadius = 0.031;
        state.omega = rpm * 2.0 * pi / 60.0;
        state.time = time;
        return state;
    };
    struct RenderResult {
        std::vector<AudioFrame> frames;
        double peak{};
        double rms{};
        double hfRatio{};
        double band430Ratio{};
        AudioDiagnostics diagnostics;
    };
    auto runAudio = [&](const EngineConfig& cfg, const AudioOptions& options, int frames, int cylinders,
                        bool burningEvents, double pressureScale = 1.0, bool limiterActive = false) {
        Acoustics mixer(cfg, 48000, 1.65, 0.0, options);
        EngineState state = makeState(4000.0, dt48, cylinders);
        state.engineFlagsValid = true;
        state.ignitionOn = true;
        state.running = true;
        state.fuelEnabled = true;
        state.pedal = 0.55;
        state.throttle = 0.55;
        RenderResult result;
        result.frames.reserve(static_cast<std::size_t>(frames));
        std::vector<double> measuredMono;
        measuredMono.reserve(static_cast<std::size_t>(frames));
        double peak = 0.0, squares = 0.0, hfEnergy = 0.0, totalEnergy = 0.0;
        int measured = 0;
        double previousMono = 0.0;
        bool hasPrevious = false;
        for (int i = 0; i < frames; ++i) {
            for (int c = 0; c < cylinders; ++c) {
                const double phaseValue = 0.5 * c;
                state.exhaustRunnerPressure[static_cast<std::size_t>(c)] = pressureScale * (
                    1800.0 * std::sin(2.0 * pi * 100.0 * state.time + phaseValue)
                    + 1200.0 * std::sin(2.0 * pi * 400.0 * state.time + 1.5 * phaseValue)
                    + 800.0 * std::sin(2.0 * pi * 1200.0 * state.time + 0.5 * phaseValue));
            }
            if (burningEvents) {
                for (int c = 0; c < cylinders; ++c) {
                    const int offset = c * 17;
                    state.cylinderBurning[static_cast<std::size_t>(c)] = ((i + offset) % 240) < 24;
                }
            }
            state.limiter = limiterActive;
            const auto output = mixer.update(state, AudioMix{true, true, true, true});
            for (int f = 0; f < output.count; ++f) {
                const auto& frame = output.values[static_cast<std::size_t>(f)];
                result.frames.push_back(frame);
                if (i >= frames / 2) {
                    peak = std::max({peak, double(std::abs(frame.left)), double(std::abs(frame.right))});
                    squares += 0.5 * (frame.left * frame.left + frame.right * frame.right);
                    ++measured;
                    const double mono = 0.5 * (frame.left + frame.right);
                    measuredMono.push_back(mono);
                    if (hasPrevious) {
                        const double diff = mono - previousMono;
                        hfEnergy += diff * diff;
                        totalEnergy += mono * mono;
                    }
                    previousMono = mono;
                    hasPrevious = true;
                }
            }
            state.time += dt48;
            state.angle = wrap(state.angle + state.omega * dt48, cycle);
        }
        result.peak = peak;
        result.rms = measured > 0 ? std::sqrt(squares / measured) : 0.0;
        result.hfRatio = hfEnergy / std::max(1e-30, totalEnergy);
        // Narrow 420-445 Hz band energy relative to the full measured mono window,
        // evaluated with a Hann window at 1 Hz resolution around 430 Hz.
        if (measuredMono.size() >= 4800) {
            const std::size_t n = measuredMono.size();
            std::vector<double> windowed(n);
            double windowedEnergy = 0.0;
            for (std::size_t i = 0; i < n; ++i) {
                const double window = 0.5 - 0.5 * std::cos(2.0 * pi * i / (n - 1));
                windowed[i] = measuredMono[i] * window;
                windowedEnergy += windowed[i] * windowed[i];
            }
            double bandEnergy = 0.0;
            for (int hz = 420; hz <= 445; ++hz) {
                double re = 0.0, im = 0.0;
                for (std::size_t i = 0; i < n; ++i) {
                    const double angle = 2.0 * pi * hz * i / 48000.0;
                    re += windowed[i] * std::cos(angle);
                    im -= windowed[i] * std::sin(angle);
                }
                bandEnergy += re * re + im * im;
            }
            result.band430Ratio = bandEnergy / std::max(1e-30, windowedEnergy * n);
        }
        result.diagnostics = mixer.diagnostics();
        return result;
    };
    const auto sameFrames = [](const std::vector<AudioFrame>& a, const std::vector<AudioFrame>& b) {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i)
            if (a[i].left != b[i].left || a[i].right != b[i].right) return false;
        return true;
    };
    // Preset composition, neutral defaults, Phase A preservation and validation.
    {
        const auto defaults = audioDefaultOptions();
        const auto resonanceGentle = audioCandidateResonanceGentleOptions();
        const auto attackGentle = audioCandidateAttackGentleOptions();
        const auto dynamicsGentle = audioCandidateDynamicsGentleOptions();
        const auto spectral = audioCandidateSpectralOptions();
        check(candidateResonanceGentleMode430GainDb == -3.0
              && candidateResonanceGentleMode430QScale == 0.85
              && candidateAttackGentleGain == 7.0
              && candidateDynamicsGentleAgcWeight == 0.75
              && candidateResonanceMode430GainDb == -4.5
              && candidateResonanceMode430QScale == 0.75
              && candidateAttackGain == 10.0
              && candidateDynamicsAgcWeight == 0.5,
              "Phase B constants preserve Phase A reference values");
        check(resonanceGentle.proceduralMode430GainDb == -3.0
              && resonanceGentle.proceduralMode430QScale == 0.85
              && resonanceGentle.exhaustAttackGain == 0.0
              && resonanceGentle.agcCorrectionWeight == 1.0
              && !resonanceGentle.agcLimiterStabilize
              && resonanceGentle.startupGate == defaults.startupGate
              && resonanceGentle.propagation == defaults.propagation,
              "resonance-gentle composes only gentle 430 Hz modal controls");
        check(attackGentle.exhaustAttackGain == 7.0
              && attackGentle.proceduralMode430GainDb == 0.0
              && attackGentle.proceduralMode430QScale == 1.0
              && attackGentle.agcCorrectionWeight == 1.0
              && !attackGentle.agcLimiterStabilize
              && attackGentle.startupGate == defaults.startupGate,
              "attack-gentle composes only the gentler firing-event detail gain");
        check(dynamicsGentle.agcCorrectionWeight == 0.75
              && dynamicsGentle.agcLimiterStabilize
              && dynamicsGentle.proceduralMode430GainDb == 0.0
              && dynamicsGentle.exhaustAttackGain == 0.0
              && dynamicsGentle.startupGate == defaults.startupGate,
              "dynamics-gentle composes weight 0.75 with limiter stabilization");
        check(spectral.proceduralMode430GainDb == -3.0
              && spectral.proceduralMode430QScale == 0.85
              && spectral.exhaustAttackGain == 7.0
              && spectral.agcCorrectionWeight == 1.0
              && !spectral.agcLimiterStabilize
              && spectral.startupGate == defaults.startupGate
              && spectral.propagation == defaults.propagation,
              "spectral combo equals resonance-gentle plus attack-gentle with legacy dynamics");
        AudioOptions manualCombo = audioCandidateResonanceGentleOptions();
        manualCombo.exhaustAttackGain = candidateAttackGentleGain;
        manualCombo.agcCorrectionWeight = 1.0;
        manualCombo.agcLimiterStabilize = false;
        check(manualCombo.proceduralMode430GainDb == spectral.proceduralMode430GainDb
              && manualCombo.proceduralMode430QScale == spectral.proceduralMode430QScale
              && manualCombo.exhaustAttackGain == spectral.exhaustAttackGain
              && manualCombo.agcCorrectionWeight == spectral.agcCorrectionWeight
              && manualCombo.agcLimiterStabilize == spectral.agcLimiterStabilize,
              "spectral combo matches explicit gentle flag composition");
        // Individual fields after a gentle preset still override cleanly.
        AudioOptions override = spectral;
        override.exhaustAttackGain = 0.0;
        check(override.proceduralMode430GainDb == -3.0
              && override.proceduralMode430QScale == 0.85
              && override.exhaustAttackGain == 0.0,
              "individual flag overrides apply on top of a Phase B preset");
        bool allAccepted = true;
        try {
            for (const auto& options : {resonanceGentle, attackGentle, dynamicsGentle, spectral})
                validateAudioOptions(options);
        } catch (...) { allAccepted = false; }
        check(allAccepted, "all Phase B presets pass option validation");
        const auto rejected = [](const AudioOptions& options) {
            try { validateAudioOptions(options); } catch (const std::invalid_argument&) { return true; }
            return false;
        };
        AudioOptions bad = resonanceGentle;
        bad.proceduralMode430GainDb = -24.5;
        check(rejected(bad), "reject out-of-range resonance-gentle modal gain");
        bad = resonanceGentle;
        bad.proceduralMode430QScale = 0.05;
        check(rejected(bad), "reject out-of-range resonance-gentle Q scale");
        bad = dynamicsGentle;
        bad.agcCorrectionWeight = 1.1;
        check(rejected(bad), "reject out-of-range dynamics-gentle AGC weight");
        bad = attackGentle;
        bad.exhaustAttackGain = 65.0;
        check(rejected(bad), "reject out-of-range attack-gentle gain");
        bad = spectral;
        bad.proceduralMode430GainDb = std::numeric_limits<double>::quiet_NaN();
        check(rejected(bad), "reject NaN spectral preset override");
    }
    // Default remains bit-identical and untouched by Phase B neutral fields.
    {
        const auto standard = audioCandidateOptions();
        const auto neutral = audioDefaultOptions();
        const auto first = runAudio(v8, standard, 1200, 8, true);
        const auto second = runAudio(v8, neutral, 1200, 8, true);
        check(sameFrames(first.frames, second.frames)
              && first.peak == second.peak && first.rms == second.rms,
              "default audio remains bit-identical with Phase B presets present");
    }
    // Resonance-gentle sits between default and Phase A strong attenuation.
    {
        const auto standard = audioCandidateOptions();
        const auto gentle = audioCandidateResonanceGentleOptions();
        const auto strong = audioCandidateResonanceOptions();
        const auto baseRun = runAudio(v8, standard, 24000, 8, false);
        const auto gentleRun = runAudio(v8, gentle, 24000, 8, false);
        const auto gentleRepeat = runAudio(v8, gentle, 24000, 8, false);
        const auto strongRun = runAudio(v8, strong, 24000, 8, false);
        metric("resonance gentle 430 ratio", gentleRun.band430Ratio);
        metric("resonance strong 430 ratio", strongRun.band430Ratio);
        metric("default 430 ratio", baseRun.band430Ratio);
        check(sameFrames(gentleRun.frames, gentleRepeat.frames)
              && std::isfinite(gentleRun.peak) && gentleRun.peak < 1.0 && gentleRun.rms > 0.0,
              "resonance-gentle is deterministic and bounded");
        check(gentleRun.band430Ratio < baseRun.band430Ratio
              && strongRun.band430Ratio < gentleRun.band430Ratio,
              "resonance-gentle attenuates 430 Hz less than Phase A resonance");
    }
    // Attack-gentle injects less detail than Phase A gain 10 and equals gain 7.
    {
        const auto gentle = audioCandidateAttackGentleOptions();
        const auto strong = audioCandidateAttackOptions();
        const auto gentleRun = runAudio(v8, gentle, 2400, 8, true);
        const auto gentleRepeat = runAudio(v8, gentle, 2400, 8, true);
        const auto strongRun = runAudio(v8, strong, 2400, 8, true);
        AudioOptions explicitGain = audioCandidateOptions();
        explicitGain.exhaustAttackGain = 7.0;
        const auto explicitRun = runAudio(v8, explicitGain, 2400, 8, true);
        metric("attack gentle rms", gentleRun.diagnostics.attackRms);
        metric("attack strong rms", strongRun.diagnostics.attackRms);
        check(sameFrames(gentleRun.frames, gentleRepeat.frames)
              && sameFrames(gentleRun.frames, explicitRun.frames)
              && gentleRun.diagnostics.attackEvents > 0
              && gentleRun.diagnostics.attackRms > 0.0
              && gentleRun.diagnostics.attackRms < strongRun.diagnostics.attackRms
              && gentleRun.hfRatio > 0.0 && gentleRun.hfRatio < strongRun.hfRatio
              && gentleRun.peak < 1.0,
              "attack-gentle is deterministic, bounded and below Phase A attack injection");
    }
    // Dynamics-gentle level spread sits between default and Phase A weight 0.5.
    {
        const auto standard = audioCandidateOptions();
        const auto gentle = audioCandidateDynamicsGentleOptions();
        const auto strong = audioCandidateDynamicsOptions();
        const auto span = [&](const AudioOptions& options) {
            const auto high = runAudio(v8, options, 24000, 8, false, 1.0);
            const auto low = runAudio(v8, options, 24000, 8, false, 0.25);
            return 20.0 * std::log10(std::max(1e-30, high.rms) / std::max(1e-30, low.rms));
        };
        const double defaultSpan = span(standard);
        const double gentleSpan = span(gentle);
        const double strongSpan = span(strong);
        metric("dynamics default level span db", defaultSpan);
        metric("dynamics gentle level span db", gentleSpan);
        metric("dynamics strong level span db", strongSpan);
        const auto gentleRun = runAudio(v8, gentle, 24000, 8, false);
        const auto gentleRepeat = runAudio(v8, gentle, 24000, 8, false);
        check(sameFrames(gentleRun.frames, gentleRepeat.frames)
              && gentleRun.diagnostics.effectiveAgcWeight == 0.75
              && defaultSpan < gentleSpan && gentleSpan < strongSpan
              && std::isfinite(gentleRun.peak) && gentleRun.peak < 1.0,
              "dynamics-gentle level spread lies between default and Phase A weight 0.5");
        const auto stabilized = runAudio(v8, gentle, 24000, 8, false, 1.0, true);
        const auto strongStabilized = runAudio(v8, strong, 24000, 8, false, 1.0, true);
        check(stabilized.diagnostics.effectiveAgcWeight > 0.95
              && stabilized.diagnostics.effectiveAgcWeight >= strongStabilized.diagnostics.effectiveAgcWeight
              && stabilized.diagnostics.effectiveAgcWeight <= 1.0
              && stabilized.peak < 1.0,
              "dynamics-gentle limiter stabilization converges toward legacy AGC");
    }
    // Combo-spectral equals both gentle controls combined with legacy dynamics,
    // is deterministic/bounded across topologies, and all gentle presets bound overload.
    {
        const auto spectral = audioCandidateSpectralOptions();
        AudioOptions manual = audioCandidateResonanceGentleOptions();
        manual.exhaustAttackGain = candidateAttackGentleGain;
        const auto first = runAudio(v8, spectral, 2400, 8, true);
        const auto repeat = runAudio(v8, spectral, 2400, 8, true);
        const auto manualRun = runAudio(v8, manual, 2400, 8, true);
        check(sameFrames(first.frames, repeat.frames)
              && sameFrames(first.frames, manualRun.frames)
              && first.diagnostics.attackEvents > 0
              && std::isfinite(first.peak) && first.peak < 1.0 && first.rms > 0.0,
              "spectral combo render matches explicit resonance-gentle + attack-gentle");
        for (const auto& [config, cylinders] : std::array<std::pair<EngineConfig, int>, 4>{
                 std::pair{v8, 8}, std::pair{inline4, 4}, std::pair{inline6, 6}, std::pair{boxer6, 6}}) {
            const auto result = runAudio(config, spectral, 1200, cylinders, true);
            check(std::isfinite(result.peak) && result.peak > 0.0 && result.peak < 1.0
                  && result.diagnostics.attackEvents > 0 && result.diagnostics.finite,
                  "spectral combo works across engine topologies");
        }
        for (const auto& options : {audioCandidateResonanceGentleOptions(),
                                    audioCandidateAttackGentleOptions(),
                                    audioCandidateDynamicsGentleOptions(), spectral}) {
            const auto overload = runAudio(v8, options, 600, 8, true, 1.0e6);
            check(std::isfinite(overload.peak) && overload.peak < 0.98
                  && overload.diagnostics.finite,
                  "Phase B preset soft limiter bounds overload");
        }
    }
}

void engineEventFlags(const std::filesystem::path& configDir) {
    const auto cfg = loadConfig(configDir / "v8.json");
    Engine engine(cfg);
    engine.setThreadCount(2);
    bool sawCrankFlag = false, sawSpark = false, sawFueling = false, sawBurning = false;
    auto run = [&](double duration, Control control) {
        const double stop = engine.state().time + duration;
        while (engine.state().time < stop - 1e-12) {
            engine.step(control, std::min(stop - engine.state().time, 1.0 / 30000.0));
            const auto& state = engine.state();
            check(state.engineFlagsValid, "engine read-only event flags valid");
            if (state.starterActive) {
                sawCrankFlag = true;
                check(state.ignitionOn && !state.running, "cranking event flags consistent");
            }
            for (int i = 0; i < state.cylinderCount; ++i) {
                const auto index = static_cast<std::size_t>(i);
                sawSpark |= state.cylinderSpark[index];
                sawFueling |= state.cylinderFueling[index];
                sawBurning |= state.cylinderBurning[index];
                if (state.cylinderFueling[index]) check(state.fuelEnabled, "fueling implies fuel enabled");
            }
        }
    };
    run(0.18, {0.0, 0.0, true, true, {}});
    const bool crankObserved = sawCrankFlag;
    run(0.30, {0.0, 0.0, true, false, {}});
    const auto runningState = engine.state();
    check(runningState.ignitionOn && runningState.running && !runningState.starterActive,
          "running event flags after start");
    check(crankObserved && sawSpark && sawFueling && sawBurning,
          "per-cylinder spark/fueling/combustion flags observed");
    run(0.12, {0.0, 0.0, false, false, {}});
    const auto stoppedState = engine.state();
    check(!stoppedState.ignitionOn && !stoppedState.running && !stoppedState.fuelEnabled
          && !stoppedState.starterActive, "ignition-off clears running/fuel flags");
}

void replayAndGhost() {
    const auto path = std::filesystem::temp_directory_path() / "kinetra-replay-validation.tmp";
    const auto ghostPath = std::filesystem::temp_directory_path() / "kinetra-ghost-validation.tmp";
    Replay replay;
    replay.frames = {
        {0.0, 0.005, {0.8, 0.0, 0.1, 0.0, 0.0, false, false, false, true}},
        {0.005, 0.005, {0.0, 0.4, -0.25, 0.1, 0.0, true, false, false, true}},
        {0.010, 0.010, {0.0, 0.0, 0.0, 0.0, 1.0, false, true, false, false}},
    };
    replay.validate();
    metric("replay duration s", replay.duration());
    saveReplay(replay, path);
    const auto loaded = loadReplay(path);
    check(loaded.frames.size() == replay.frames.size()
          && loaded.frames[1].input.brake == 0.4
          && loaded.frames[1].input.shiftUp
          && loaded.frames[2].input.clutch == 1.0
          && !loaded.frames[2].input.ignition
          && loaded.duration() == replay.duration(),
          "replay file round-trip");
    std::filesystem::remove(path);
    auto badReplay = [](std::string_view document) {
        try { (void)parseReplay(document); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    };
    check(badReplay("bad_magic\ntime_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition\n"),
          "replay rejects wrong magic/header");
    check(badReplay("kinetra_replay_v1\ntime_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition\n0,0.01,0,0,0,0,0,0,0,0,1\n0.01,0.01,0.1\n"),
          "replay rejects wrong column count");
    check(badReplay("kinetra_replay_v1\ntime_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition\n0,0.01,0,0,0,0,0,0,0,0,1\n0.02,0.01,0,0,0,0,0,0,0,0,1\n"),
          "replay rejects noncontiguous timestamps");
    check(badReplay("kinetra_replay_v1\ntime_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition\n0,0.01,1.5,0,0,0,0,0,0,0,1\n"),
          "replay rejects out-of-range input");
    check(badReplay("kinetra_replay_v1\ntime_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition\n0,0.01,0,0,0,0,0,2,0,0,1\n"),
          "replay rejects invalid boolean");
    check(badReplay("kinetra_replay_v1\ntime_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition\n0,0,0,0,0,0,0,0,0,0,1\n"),
          "replay rejects nonpositive timestep");

    LapGhost ghost;
    ghost.lapTime = 26.25;
    ghost.samples = {
        {0.0, 0.0, -70.0, -45.0, 0.0, 20.0, 0.0},
        {0.05, 0.05, -69.0, -45.0, 0.01, 21.0, 4.0},
        {0.10, 0.10, -68.0, -45.0, 0.02, 22.0, 5.0},
    };
    ghost.validate();
    saveLapGhost(ghost, ghostPath);
    const auto loadedGhost = loadLapGhost(ghostPath);
    check(loadedGhost.lapTime == ghost.lapTime && loadedGhost.samples.size() == 3
          && loadedGhost.samples[2].x == -68.0 && loadedGhost.samples[2].lateralAcceleration == 5.0,
          "ghost file round-trip");
    std::filesystem::remove(ghostPath);
    auto badGhost = [](std::string_view document) {
        try { (void)parseLapGhost(document); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    };
    check(badGhost("kinetra_ghost_v1\nlap_time_s,0\ntime_s,lap_time_s,x_m,y_m,yaw_rad,speed_m_s,lateral_m_s2\n0,0,0,0,0,0,0\n"),
          "ghost rejects zero lap time");
    check(badGhost("kinetra_ghost_v1\nlap_time_s,10\ntime_s,lap_time_s,x_m,y_m,yaw_rad,speed_m_s,lateral_m_s2\n0.2,0.1,0,0,0,0,0\n0.1,0.2,0,0,0,0,0\n"),
          "ghost rejects unordered samples");
    LapTimer timer(100.0);
    timer.seedBestLap(12.5);
    timer.reset();
    check(timer.bestLapTime() == 12.5, "lap timer preserves seeded best through reset");
    bool invalidSeed = false;
    try { timer.seedBestLap(-1.0); }
    catch (const std::invalid_argument&) { invalidSeed = true; }
    check(invalidSeed, "lap timer rejects invalid seeded best");
}

void engineOperations(EngineConfig cfg,bool cuda) {
    cfg.crossover=cuda?2:0;
    Engine engine(cfg);
    if(cuda) engine.setCuda(true);
    else engine.setThreadCount(3);
    const auto before=engine.inventory();
    double peakPressure=0;
    auto acoustics=std::make_unique<Acoustics>(48000,1.65,0,cfg.intakeBranches()==2);
    std::uint64_t outputFrames{};
    double audioPeak=0;
    auto run=[&](double duration,Control input) {
        const double stop=engine.state().time+duration;
        const double start=engine.state().time;
        double mean=0;
        while(stop-engine.state().time>1e-11) {
            const double dt=engine.step(input,std::min(stop-engine.state().time,1.0/30000));
            const auto& state=engine.state();
            mean+=state.rpm()*dt;
            peakPressure=std::max(peakPressure,engine.cylinders()[0].state().p);
            const auto audio=acoustics->update(state);
            outputFrames+=audio.count;
            for(int i=0;i<audio.count;++i)
                audioPeak=std::max({audioPeak,double(std::abs(audio.values[i].left)),double(std::abs(audio.values[i].right))});
        }
        return mean/(stop-start);
    };
    if(cuda) {
        run(0.14,{0,0,true,true,{}});
        engine.refreshFields();
        balance(engine,before);
        check(engine.state().rpm()>100,"CUDA cranking");
        check(engine.state().engineFlagsValid && engine.state().ignitionOn
              && (engine.state().starterActive || engine.state().running),
              "CUDA engine read-only event flags");
        check(std::abs(engine.state().exhaustOutletRadius - 0.5 * engine.config().tailDiameter) < 1e-12,
              "CUDA engine outlet metadata");
#ifdef KINETRA_HAS_CUDA
        camPhasing(cfg,true);
        cudaPipe(53);
        cudaPipe(128);
        cudaPipe(53,true);
        cudaPipe(149,true);
        thermalEngine(cfg,true);
        cfg.gasModel=1;
        dualIntake(cfg,true,true);
        Pipe parallel(1,400,1,{1,0,1,1});
        for(int i=200;i<400;++i) parallel.set(i,{0.125,0,0.1,0});
        CudaNetwork device({&parallel,1});
        constexpr int subdivisions=500;
        device.advanceFixed({&parallel,1},0.2/subdivisions,subdivisions);
        device.download({&parallel,1});
        double error=0;
        for(int i=0;i<400;++i) error+=std::abs(parallel.at(i).rho-exactSod((i+0.5)/400).rho)/400;
        metric("CUDA Sod density L1",error);
        check(error<0.006,"CUDA shock tube");
#endif
        return;
    }
    const auto start=run(0.85,{0,0,true,true,{}});
    check(start>400,"engine start");
    run(3.35,{0,0,true,false,{}});
    const auto idle=run(1.0,{0,0,true,false,{}});
    metric("warm idle mean RPM",idle);
    check(idle>680&&idle<1110,"engine idle");
    const auto rev=run(0.55,{0.72,0,true,false,{}});
    const double preBrake=engine.state().rpm();
    metric("unloaded peak before dyno RPM",preBrake);
    check(rev>idle&&preBrake>2200,"free rev under combustion torque");
    const auto loaded=run(0.60,{0.30,580,true,false,{}});
    const double postBrake=engine.state().rpm();
    metric("RPM after applying dynamometer load",postBrake);
    check(postBrake<preBrake-300 && loaded<preBrake,"dynamometer response");
    run(1.1,{0,650,false,false,{}});
    metric("stalled RPM",engine.state().rpm());
    check(engine.state().rpm()<20,"stall under load");
    const auto restart=run(0.85,{0,0,true,true,{}});
    metric("restart mean RPM",restart);
    check(restart>350,"starter restart");
    metric("cylinder peak pressure Pa",peakPressure);
    metric("offline audio peak full scale",audioPeak);
    check(peakPressure>2e6&&peakPressure<15e6,"combustion pressure");
    check(audioPeak>0.005&&audioPeak<0.98,"physical audio level");
    check(std::abs(double(outputFrames)-engine.state().time*48000)<1.01,"adaptive uniform audio sampling");
    balance(engine,before);

    cfg.crossover=1;
    Engine crossover(cfg);
    const auto inventory=crossover.inventory();
    const double duration=0.075;
    while(crossover.state().time<duration)
        crossover.step({0.2,0,true,true,{}},std::min(duration-crossover.state().time,1.0/30000));
    balance(crossover,inventory);
    thermalEngine(cfg,false);
    dualIntake(cfg,false,false);
    cfg.gasModel=1;
    dualIntake(cfg,true,false);
}

} // namespace

void physicalAudioTest() {
    using namespace kinetra;
    AudioOptions options = audioDefaultOptions();
    options.exhaustSource = ExhaustSource::volumeMonopole;
    options.exhaustIr = ExhaustIrMode::dry;
    options.mastering = MasteringMode::raw;
    options.exhaustStaticGain = 0.01;
    options.notchHalfOrder = options.notchFirstOrder = false;
    constexpr double frequency = 100.0;
    constexpr double amplitude = 0.005;
    const auto measure = [&](double distance, double flowAmplitude) {
        Acoustics mixer(48000, distance, 0.0, false, false, false, options);
        EngineState state;
        state.cylinderCount = 8;
        state.omega = 100.0;
        double derivativeSquares = 0.0, pressureSquares = 0.0;
        int count = 0;
        for (int i = 1; i <= 24000; ++i) {
            state.time = i / 48000.0;
            state.exhaustFlow[0] = 0.01 + flowAmplitude * std::sin(2 * pi * frequency * state.time);
            AudioStemFrames stems;
            const auto frames = mixer.update(state, AudioMix{true, false, false, false}, &stems);
            if (i <= 12000) continue;
            for (int j = 0; j < frames.count; ++j) {
                const double derivative = stems.preIr[j].left;
                const double pressure = stems.preMastering[j].left;
                derivativeSquares += derivative * derivative;
                pressureSquares += pressure * pressure;
                ++count;
            }
        }
        check(count > 11000, "monopole audio frame count");
        return std::array{std::sqrt(derivativeSquares / count), std::sqrt(pressureSquares / count)};
    };
    const auto zero = measure(1.65, 0.0);
    check(zero[0] < 1e-6 && zero[1] < 1e-6, "constant outlet flow is acoustically silent");
    for (double distance : {1.65, 3.3}) {
        const auto actual = measure(distance, amplitude);
        const double derivative = 2 * pi * frequency * amplitude / std::sqrt(2.0);
        const double radius = std::hypot(distance, -0.0875 + 0.42);
        const double direct = std::hypot(radius, 1.18 - 0.29);
        const double ground = std::hypot(radius, 1.18 + 0.29);
        const double airDensity = atmosphere / (gasR * roomTemperature);
        const double c = std::sqrt(gammaGas * gasR * roomTemperature);
        const double a = 1 / direct;
        const double b = 0.23 / ground;
        const double pressure = derivative * airDensity / (4 * pi) *
             std::sqrt(a*a + b*b + 2*a*b*std::cos(2*pi*frequency*(ground-direct)/c));
        metric("monopole derivative relative error", std::abs(actual[0]/derivative-1));
        metric("monopole pressure relative error", std::abs(actual[1]/pressure-1));
        check(std::abs(actual[0]/derivative-1) < 0.01, "physical volume derivative amplitude");
        check(std::abs(actual[1]/pressure-1) < 0.01, "monopole pressure and geometric spreading");
        const auto half = measure(distance, amplitude * 0.5);
        check(std::abs(half[1]/actual[1]-0.5) < 0.005, "monopole linearity");
    }
}

int main(int argc, char** argv) {
    try {
        if (argc<2||argc>3) throw std::runtime_error("expected path to V8 configuration and optional test mode");
        if(argc==3) {
            const std::string option=argv[2];
            if(option=="--waveguide") {
                acousticWaveguide(loadConfig(argv[1]));
                return 0;
            }
            if(option=="--acoustic-bandwidth") {
                acousticBandwidth();
                return 0;
            }
            if(option=="--physical-audio") {
                physicalAudioTest();
                std::cout << "Validation passed\n";
                return 0;
            }
            if(option=="--assists") {
                driveAssistToggles(loadConfig(argv[1]));
                std::cout << "Validation passed\n";
                return 0;
            }
            if(option!="--engine"&&option!="--cuda") throw std::runtime_error("unknown test mode");
            engineOperations(loadConfig(argv[1]),option=="--cuda");
        } else {
            mechanics(argv[1]);
            exhaustPipeThermalGeometry(loadConfig(argv[1]));
            dynoHold();
            dynoCurve(argv[1]);
            gaugeHelpers(argv[1]);
            keyboardInputErgonomics();
            keyboardShiftGateTest();
            playbackLatencyProbe();
            sod();
            acoustics();
            thermalGas();
            stereoIntake();
            audioChain();
            physicalAudioTest();
            driveline(loadConfig(argv[1]));
            vehicle();
            trackTest();
            tireAudioTest();
            startupAudioGateTest();
            audioRealismCandidates(std::filesystem::path(argv[1]).parent_path());
            audioFidelityExperiments(std::filesystem::path(argv[1]).parent_path());
            audioPhaseACandidates(std::filesystem::path(argv[1]).parent_path());
            audioPhaseBGentleCandidates(std::filesystem::path(argv[1]).parent_path());
            engineEventFlags(std::filesystem::path(argv[1]).parent_path());
            replayAndGhost();
            drivePresets(std::filesystem::path(argv[1]).parent_path() / "r8-oval.json");
            driveLayoutSelection(loadConfig(argv[1]), std::filesystem::path(argv[1]).parent_path());
            trackCatalogTest(loadConfig(argv[1]), std::filesystem::path(argv[1]).parent_path());
            idleGovernorPresets(std::filesystem::path(argv[1]).parent_path());
            shiftSchedule(std::filesystem::path(argv[1]).parent_path());
            driveSession(loadConfig(argv[1]));
            driveAssistToggles(loadConfig(argv[1]));
            keyboardDriveIntegration(loadConfig(argv[1]));
            keyboardManualLaunchTest(loadConfig(argv[1]));
            geometryFlow();
            expansion();
            preparedStepLimit();
            preparedStepLimit(true);
            inline6Engine(std::filesystem::path(argv[1]).parent_path() / "inline6.json");
            boxer6Engine(std::filesystem::path(argv[1]).parent_path() / "boxer6.json");
            auto cfg=loadConfig(argv[1]);
            workerParity(cfg);
            camPhasing(cfg);
            cfg.gasModel=1;
            workerParity(cfg);
        }
        std::cout << "Validation passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Validation failed: " << error.what() << '\n';
        return 1;
    }
}
