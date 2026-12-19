#pragma once

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace kinetra {

struct TrackPoint {
    double x{}, y{}, z{}; // m, 3D centerline position
    double banking{};     // rad, positive raises the left edge of the road
};

// Original procedural closed circuit description. No external track assets.
struct TrackConfig {
    std::vector<TrackPoint> centerline; // closed loop, at least 3 points
    double width{12.0};                 // total drivable width, m
    double surfaceGrip{1.0};            // tire grip multiplier on track
    double offTrackGrip{0.45};          // tire grip multiplier outside track limits
    double barrierRunoff{12.0};         // m of run-off beyond each road edge before the barrier

    void validate() const;
};

class Track {
public:
    struct Sample {
        double s{}; // arc length from start line, [0, length)
        double x{}, y{}, z{};
        double banking{};
        double tangentX{1}, tangentY{}, tangentZ{};
        std::size_t segment{};
    };
    struct Projection {
        double s{};          // arc length of closest centerline point
        double lateral{};    // signed offset, positive to the left of travel
        double distance{};   // absolute planar distance to the centerline
        double x{}, y{};     // closest centerline point
        double z{};
        double banking{};
        double tangentX{}, tangentY{}, tangentZ{};
        std::size_t segment{};
    };
    struct Surface {
        double height{};          // m, road plane height at the query point
        double normalX{}, normalY{}, normalZ{1}; // unit surface normal
        double grip{1.0};
        double lateral{};
        double z{};               // centerline height at the projection
        double banking{};
        std::size_t segment{};
    };

    explicit Track(TrackConfig config);

    [[nodiscard]] const TrackConfig& config() const { return config_; }
    [[nodiscard]] double length() const { return length_; }
    [[nodiscard]] double width() const { return config_.width; }
    [[nodiscard]] Sample sample(double s) const;
    [[nodiscard]] Projection project(double x, double y) const;
    // Localized closest-segment query for continuous vehicle-substep surface
    // updates. Searches a small segment window around hintSegment and falls
    // back to the exact global projection if the optimum is at the window edge
    // or the hint is invalid. Result is identical to project().
    [[nodiscard]] Projection projectNear(double x, double y, std::size_t hintSegment,
                                         std::size_t& usedSegment) const;
    [[nodiscard]] Surface surface(double x, double y) const;
    // Build the local road plane surface from an existing projection,
    // including both longitudinal centerline grade and lateral banking.
    [[nodiscard]] Surface surface(const Projection& projection, double x, double y) const;
    [[nodiscard]] bool onTrack(double lateralOffset) const;
    [[nodiscard]] bool beyondBarrier(double lateralOffset) const;
    [[nodiscard]] double barrierLimit() const { return 0.5 * config_.width + config_.barrierRunoff; }
    [[nodiscard]] double surfaceGrip(double lateralOffset) const;

private:
    TrackConfig config_;
    std::vector<double> cumulative_; // segment start arc lengths, size == segments
    std::vector<double> segmentLength_;
    // C1 cubic-Hermite elevation/banking tangents at centerline vertices
    // (derivative with respect to 3D arc length), making longitudinal
    // grade and banking continuous across segment boundaries.
    std::vector<double> elevationSlope_;
    std::vector<double> bankingSlope_;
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
    // Seed a best lap from an existing timing/ghost record. reset() keeps it.
    void seedBestLap(double lapTime);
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
    double seededBestLap_{};
    bool initialized_{};
    bool timing_{};
};

} // namespace kinetra
