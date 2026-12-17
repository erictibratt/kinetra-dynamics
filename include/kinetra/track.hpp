#pragma once

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace kinetra {

struct TrackPoint {
    double x{}, y{}; // m, planar position
};

// Original procedural closed circuit description. No external track assets.
struct TrackConfig {
    std::vector<TrackPoint> centerline; // closed loop, at least 3 points
    double width{12.0};                 // total drivable width, m
    double surfaceGrip{1.0};            // tire grip multiplier on track
    double offTrackGrip{0.45};          // tire grip multiplier outside track limits

    void validate() const;
};

class Track {
public:
    struct Sample {
        double s{}; // arc length from start line, [0, length)
        double x{}, y{};
        double tangentX{1}, tangentY{};
        std::size_t segment{};
    };
    struct Projection {
        double s{};          // arc length of closest centerline point
        double lateral{};    // signed offset, positive to the left of travel
        double distance{};   // absolute distance to the centerline
        double x{}, y{};     // closest centerline point
        double tangentX{}, tangentY{};
        std::size_t segment{};
    };

    explicit Track(TrackConfig config);

    [[nodiscard]] const TrackConfig& config() const { return config_; }
    [[nodiscard]] double length() const { return length_; }
    [[nodiscard]] double width() const { return config_.width; }
    [[nodiscard]] Sample sample(double s) const;
    [[nodiscard]] Projection project(double x, double y) const;
    [[nodiscard]] bool onTrack(double lateralOffset) const;
    [[nodiscard]] double surfaceGrip(double lateralOffset) const;

private:
    TrackConfig config_;
    std::vector<double> cumulative_; // segment start arc lengths, size == segments
    std::vector<double> segmentLength_;
    double length_{};
};

// Simple start/finish crossing tracker for a closed track. Arc length s must
// come from Track::project while the vehicle is on or near the track.
class LapTimer {
public:
    struct Update {
        bool lapCompleted{};
        double lapTime{};
        bool wrongWay{};
    };
    explicit LapTimer(double trackLength);

    Update update(double time, double s, bool valid);
    void reset();
    [[nodiscard]] int lapCount() const { return laps_; }
    [[nodiscard]] double currentLapTime() const { return currentLapTime_; }
    [[nodiscard]] double bestLapTime() const { return bestLapTime_; }

private:
    double trackLength_;
    double lastS_{};
    double lapStartTime_{};
    double currentLapTime_{};
    double bestLapTime_{};
    int laps_{};
    bool initialized_{};
    bool timing_{};
};

} // namespace kinetra
