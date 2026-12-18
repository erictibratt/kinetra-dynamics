#include "kinetra/replay.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace kinetra {
namespace {

constexpr std::string_view replayMagic = "kinetra_replay_v1";
constexpr std::string_view replayHeader =
    "time_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition,reverse";
constexpr std::string_view replayHeaderLegacy =
    "time_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition";
constexpr std::string_view ghostMagic = "kinetra_ghost_v1";
constexpr std::string_view ghostHeader =
    "time_s,lap_time_s,x_m,y_m,yaw_rad,speed_m_s,lateral_m_s2";

void fail(const std::string& message) { throw std::invalid_argument("invalid replay/ghost file: " + message); }

std::string_view trim(std::string_view line) {
    while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.remove_suffix(1);
    while (!line.empty() && (line.front() == ' ' || line.front() == '\t')) line.remove_prefix(1);
    return line;
}

std::vector<std::string_view> split(std::string_view line) {
    std::vector<std::string_view> fields;
    std::size_t start = 0;
    for (;;) {
        const auto comma = line.find(',', start);
        if (comma == std::string_view::npos) {
            fields.push_back(line.substr(start));
            return fields;
        }
        fields.push_back(line.substr(start, comma - start));
        start = comma + 1;
    }
}

std::vector<std::string_view> lines(std::string_view document) {
    std::vector<std::string_view> result;
    std::size_t start = 0;
    while (start <= document.size()) {
        const auto newline = document.find('\n', start);
        const auto end = newline == std::string_view::npos ? document.size() : newline;
        auto line = trim(document.substr(start, end - start));
        if (!line.empty()) result.push_back(line);
        if (newline == std::string_view::npos) break;
        start = newline + 1;
    }
    return result;
}

double numberField(std::string_view field, const char* name) {
    double value{};
    const auto parsed = std::from_chars(field.data(), field.data() + field.size(), value);
    if (parsed.ec != std::errc{} || parsed.ptr != field.data() + field.size() || !std::isfinite(value))
        fail(std::string("invalid numeric field ") + name);
    return value;
}

bool boolField(std::string_view field, const char* name) {
    if (field == "0") return false;
    if (field == "1") return true;
    fail(std::string("expected 0 or 1 for ") + name);
}

std::string format(double value) {
    char buffer[64]{};
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    if (result.ec != std::errc{}) throw std::runtime_error("could not format replay number");
    return std::string(buffer, result.ptr);
}

void validateInput(const DriverInput& input) {
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!(finite(input.throttle) && finite(input.brake) && finite(input.steer)
          && finite(input.handbrake) && finite(input.clutch)))
        fail("driver input contains a non-finite value");
    if (input.throttle < 0 || input.throttle > 1 || input.brake < 0 || input.brake > 1
        || input.handbrake < 0 || input.handbrake > 1 || input.clutch < 0 || input.clutch > 1
        || input.steer < -1 || input.steer > 1)
        fail("driver input is outside its valid range");
}

void validateSample(const GhostSample& sample) {
    if (!(std::isfinite(sample.time) && std::isfinite(sample.lapTime)
          && std::isfinite(sample.x) && std::isfinite(sample.y) && std::isfinite(sample.yaw)
          && std::isfinite(sample.speed) && std::isfinite(sample.lateralAcceleration)))
        fail("ghost sample contains a non-finite value");
}

} // namespace

double Replay::duration() const {
    double total = 0.0;
    for (const auto& frame : frames) total += frame.dt;
    return total;
}

void Replay::validate() const {
    if (frames.empty()) fail("replay has no frames");
    double expected = 0.0;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        if (!(std::isfinite(frame.time) && std::isfinite(frame.dt) && frame.dt > 0.0))
            fail("replay frame has invalid time or timestep");
        if (std::abs(frame.time - expected) > 1e-6)
            fail("replay frame timestamps are not contiguous from zero");
        validateInput(frame.input);
        expected += frame.dt;
    }
}

Replay parseReplay(std::string_view document) {
    const auto rows = lines(document);
    if (rows.size() < 2 || rows[0] != replayMagic
        || (rows[1] != replayHeader && rows[1] != replayHeaderLegacy))
        fail("unexpected replay magic or header");
    const bool legacy = rows[1] == replayHeaderLegacy;
    Replay replay;
    replay.frames.reserve(rows.size() - 2);
    for (std::size_t i = 2; i < rows.size(); ++i) {
        const auto fields = split(rows[i]);
        if (fields.size() != (legacy ? 11u : 12u)) fail("replay row has the wrong number of columns");
        ReplayFrame frame;
        frame.time = numberField(fields[0], "time_s");
        frame.dt = numberField(fields[1], "dt_s");
        frame.input.throttle = numberField(fields[2], "throttle");
        frame.input.brake = numberField(fields[3], "brake");
        frame.input.steer = numberField(fields[4], "steer");
        frame.input.handbrake = numberField(fields[5], "handbrake");
        frame.input.clutch = numberField(fields[6], "clutch");
        frame.input.shiftUp = boolField(fields[7], "shift_up");
        frame.input.shiftDown = boolField(fields[8], "shift_down");
        frame.input.reset = boolField(fields[9], "reset");
        frame.input.ignition = boolField(fields[10], "ignition");
        frame.input.reverse = legacy ? false : boolField(fields[11], "reverse");
        replay.frames.push_back(frame);
    }
    replay.validate();
    return replay;
}

Replay loadReplay(const std::filesystem::path& file) {
    std::ifstream input(file, std::ios::binary);
    if (!input) throw std::runtime_error("cannot read replay file");
    std::ostringstream document;
    document << input.rdbuf();
    return parseReplay(document.str());
}

std::string replayCsv(const Replay& replay) {
    replay.validate();
    std::ostringstream out;
    out << replayMagic << "\n" << replayHeader << "\n";
    for (const auto& frame : replay.frames) {
        out << format(frame.time) << ',' << format(frame.dt) << ','
            << format(frame.input.throttle) << ',' << format(frame.input.brake) << ','
            << format(frame.input.steer) << ',' << format(frame.input.handbrake) << ','
            << format(frame.input.clutch) << ','
            << (frame.input.shiftUp ? 1 : 0) << ',' << (frame.input.shiftDown ? 1 : 0) << ','
            << (frame.input.reset ? 1 : 0) << ',' << (frame.input.ignition ? 1 : 0) << ','
            << (frame.input.reverse ? 1 : 0) << '\n';
    }
    return out.str();
}

void saveReplay(const Replay& replay, const std::filesystem::path& file) {
    std::ofstream out(file, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write replay file");
    out << replayCsv(replay);
    if (!out) throw std::runtime_error("replay file write failed");
}

void LapGhost::validate() const {
    if (!(std::isfinite(lapTime) && lapTime > 0.0)) fail("ghost lap time must be positive and finite");
    if (samples.empty()) fail("ghost has no samples");
    double previousTime = -1.0;
    double previousLapTime = -1.0;
    for (const auto& sample : samples) {
        validateSample(sample);
        if (sample.time < previousTime - 1e-9 || sample.lapTime < previousLapTime - 1e-9)
            fail("ghost samples are not ordered in time");
        if (sample.time < 0.0 || sample.lapTime < 0.0 || sample.lapTime > lapTime + 1e-6)
            fail("ghost sample time is outside the lap");
        previousTime = sample.time;
        previousLapTime = sample.lapTime;
    }
}

LapGhost parseLapGhost(std::string_view document) {
    const auto rows = lines(document);
    if (rows.size() < 4 || rows[0] != ghostMagic || rows[2] != ghostHeader)
        fail("unexpected ghost magic or header");
    const auto metadata = split(rows[1]);
    if (metadata.size() != 2 || metadata[0] != "lap_time_s") fail("missing ghost lap_time_s metadata");
    LapGhost ghost;
    ghost.lapTime = numberField(metadata[1], "lap_time_s");
    ghost.samples.reserve(rows.size() - 3);
    for (std::size_t i = 3; i < rows.size(); ++i) {
        const auto fields = split(rows[i]);
        if (fields.size() != 7) fail("ghost row has the wrong number of columns");
        GhostSample sample;
        sample.time = numberField(fields[0], "time_s");
        sample.lapTime = numberField(fields[1], "lap_time_s");
        sample.x = numberField(fields[2], "x_m");
        sample.y = numberField(fields[3], "y_m");
        sample.yaw = numberField(fields[4], "yaw_rad");
        sample.speed = numberField(fields[5], "speed_m_s");
        sample.lateralAcceleration = numberField(fields[6], "lateral_m_s2");
        ghost.samples.push_back(sample);
    }
    ghost.validate();
    return ghost;
}

LapGhost loadLapGhost(const std::filesystem::path& file) {
    std::ifstream input(file, std::ios::binary);
    if (!input) throw std::runtime_error("cannot read ghost file");
    std::ostringstream document;
    document << input.rdbuf();
    return parseLapGhost(document.str());
}

std::string lapGhostCsv(const LapGhost& ghost) {
    ghost.validate();
    std::ostringstream out;
    out << ghostMagic << "\n" << "lap_time_s," << format(ghost.lapTime) << "\n" << ghostHeader << "\n";
    for (const auto& sample : ghost.samples) {
        out << format(sample.time) << ',' << format(sample.lapTime) << ','
            << format(sample.x) << ',' << format(sample.y) << ','
            << format(sample.yaw) << ',' << format(sample.speed) << ','
            << format(sample.lateralAcceleration) << '\n';
    }
    return out.str();
}

void saveLapGhost(const LapGhost& ghost, const std::filesystem::path& file) {
    std::ofstream out(file, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write ghost file");
    out << lapGhostCsv(ghost);
    if (!out) throw std::runtime_error("ghost file write failed");
}

LapGhostRecorder::LapGhostRecorder(LapGhost initial, double sampleInterval)
    : best_(std::move(initial)), sampleInterval_(sampleInterval) {
    if (!(std::isfinite(sampleInterval_) && sampleInterval_ > 0.0))
        throw std::invalid_argument("ghost sample interval must be positive and finite");
    if (!best_.samples.empty() || best_.lapTime > 0.0) best_.validate();
    else best_ = {};
}

bool LapGhostRecorder::observe(const DriveSession& session) {
    const auto telemetry = session.telemetry();
    const auto& state = session.vehicleState();
    if ((previousSessionTime_ >= 0.0 && telemetry.time + 1e-9 < previousSessionTime_)
        || telemetry.laps < lastLaps_) {
        current_.clear();
        nextSampleTime_ = telemetry.time;
        lastLaps_ = telemetry.laps;
    }
    bool newBest = false;
    if (telemetry.laps > lastLaps_) {
        if (telemetry.lastLapTime > 0.0
            && (best_.lapTime <= 0.0 || telemetry.lastLapTime < best_.lapTime - 1e-9)) {
            best_.lapTime = telemetry.lastLapTime;
            best_.samples = current_;
            if (!best_.samples.empty()) {
                best_.samples.back().lapTime = telemetry.lastLapTime;
            } else {
                best_.samples.push_back({telemetry.time, telemetry.lastLapTime, state.x, state.y,
                                         state.yaw, telemetry.speed, telemetry.lateralAcceleration});
            }
            newBest = true;
        }
        current_.clear();
        nextSampleTime_ = telemetry.time;
    }
    if (telemetry.time + 1e-12 >= nextSampleTime_) {
        current_.push_back({telemetry.time, telemetry.lapTime, state.x, state.y, state.yaw,
                            telemetry.speed, telemetry.lateralAcceleration});
        nextSampleTime_ = telemetry.time + sampleInterval_;
    }
    previousSessionTime_ = telemetry.time;
    lastLaps_ = telemetry.laps;
    return newBest;
}

} // namespace kinetra
