#pragma once

#include "kinetra/drive_session.hpp"

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace kinetra {

// Deterministic fixed-step input replay. Each frame applies one recorded
// DriverInput over frame.dt seconds; time is the simulation timestamp at the
// start of that frame (starting at zero for a freshly reset session).
struct ReplayFrame {
    double time{};
    double dt{};
    DriverInput input;
};

struct Replay {
    std::vector<ReplayFrame> frames;

    [[nodiscard]] double duration() const;
    void validate() const;
};

[[nodiscard]] Replay parseReplay(std::string_view document);
[[nodiscard]] Replay loadReplay(const std::filesystem::path& file);
[[nodiscard]] std::string replayCsv(const Replay& replay);
void saveReplay(const Replay& replay, const std::filesystem::path& file);

// Best-lap ghost trajectory sampled from DriveSession telemetry. It stores the
// lap time plus the vehicle path/attitude/speed samples needed by a ghost
// overlay or lap-delta tooling.
struct GhostSample {
    double time{}, lapTime{};
    double x{}, y{}, yaw{};
    double speed{}, lateralAcceleration{};
};

struct LapGhost {
    double lapTime{};
    std::vector<GhostSample> samples;

    void validate() const;
};

[[nodiscard]] LapGhost parseLapGhost(std::string_view document);
[[nodiscard]] LapGhost loadLapGhost(const std::filesystem::path& file);
[[nodiscard]] std::string lapGhostCsv(const LapGhost& ghost);
void saveLapGhost(const LapGhost& ghost, const std::filesystem::path& file);

// Tracks the current lap and replaces the stored best ghost whenever a faster
// lap completes. Existing best files can be loaded and passed in; seed the
// session's DriveOptions::seededBestLap from ghost.lapTime to carry the best
// time across sessions. observe() returns true when best() changed.
class LapGhostRecorder {
public:
    explicit LapGhostRecorder(LapGhost initial = {}, double sampleInterval = 0.05);

    bool observe(const DriveSession& session);
    [[nodiscard]] const LapGhost& best() const { return best_; }
    [[nodiscard]] double sampleInterval() const { return sampleInterval_; }

private:
    LapGhost best_;
    double sampleInterval_{0.05};
    double nextSampleTime_{};
    double previousSessionTime_{-1.0};
    int lastLaps_{};
    std::vector<GhostSample> current_;
};

} // namespace kinetra
