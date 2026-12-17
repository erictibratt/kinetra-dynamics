#include "kinetra/track.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace kinetra {
namespace {

void requireFinite(double value, const char* name) {
    if (!std::isfinite(value)) throw std::invalid_argument(std::string(name) + " must be finite");
}

double wrapDistance(double value, double period) {
    value = std::fmod(value, period);
    if (value < 0) value += period;
    return value;
}

} // namespace

void TrackConfig::validate() const {
    if (centerline.size() < 3) throw std::invalid_argument("track centerline needs at least three points");
    requireFinite(width, "track width");
    requireFinite(surfaceGrip, "track surface grip");
    requireFinite(offTrackGrip, "track off-track grip");
    requireFinite(barrierRunoff, "track barrier run-off");
    if (!(width > 0)) throw std::invalid_argument("track width must be positive");
    if (!(surfaceGrip >= 0 && offTrackGrip >= 0)) throw std::invalid_argument("track grip must be nonnegative");
    if (!(barrierRunoff >= 0)) throw std::invalid_argument("track barrier run-off must be nonnegative");
    for (const auto& point : centerline) {
        requireFinite(point.x, "track x coordinate");
        requireFinite(point.y, "track y coordinate");
        requireFinite(point.z, "track z coordinate");
        requireFinite(point.banking, "track banking angle");
        if (!(std::abs(point.banking) < 1.2))
            throw std::invalid_argument("track banking angle out of range");
    }
    const std::size_t count = centerline.size();
    for (std::size_t i = 0; i < count; ++i) {
        const auto& a = centerline[i];
        const auto& b = centerline[(i + 1) % count];
        if (std::hypot(b.x - a.x, b.y - a.y) < 1e-6)
            throw std::invalid_argument("track centerline has a zero-length segment");
    }
    double signedArea = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto& a = centerline[i];
        const auto& b = centerline[(i + 1) % count];
        signedArea += a.x * b.y - b.x * a.y;
    }
    if (std::abs(signedArea) < 1e-6) throw std::invalid_argument("track centerline has no enclosed area");
}

Track::Track(TrackConfig config) : config_(std::move(config)) {
    config_.validate();
    const std::size_t count = config_.centerline.size();
    cumulative_.resize(count);
    segmentLength_.resize(count);
    double total = 0;
    for (std::size_t i = 0; i < count; ++i) {
        cumulative_[i] = total;
        const auto& a = config_.centerline[i];
        const auto& b = config_.centerline[(i + 1) % count];
        const double length = std::hypot(b.x - a.x, b.y - a.y, b.z - a.z);
        segmentLength_[i] = length;
        total += length;
    }
    length_ = total;
}

Track::Sample Track::sample(double s) const {
    const double wrapped = wrapDistance(s, length_);
    const auto it = std::upper_bound(cumulative_.begin(), cumulative_.end(), wrapped);
    const std::size_t segment = it == cumulative_.begin()
        ? 0
        : static_cast<std::size_t>(std::distance(cumulative_.begin(), it) - 1);
    const auto& a = config_.centerline[segment];
    const auto& b = config_.centerline[(segment + 1) % config_.centerline.size()];
    const double fraction = std::clamp((wrapped - cumulative_[segment]) / segmentLength_[segment], 0.0, 1.0);
    Sample result;
    result.s = wrapped;
    result.x = a.x + fraction * (b.x - a.x);
    result.y = a.y + fraction * (b.y - a.y);
    result.z = a.z + fraction * (b.z - a.z);
    result.banking = a.banking + fraction * (b.banking - a.banking);
    const double horizontal = std::hypot(b.x - a.x, b.y - a.y);
    result.tangentX = (b.x - a.x) / horizontal;
    result.tangentY = (b.y - a.y) / horizontal;
    result.tangentZ = (b.z - a.z) / segmentLength_[segment];
    result.segment = segment;
    return result;
}

Track::Projection Track::project(double x, double y) const {
    if (!std::isfinite(x) || !std::isfinite(y))
        throw std::invalid_argument("track projection point must be finite");
    Projection best;
    double bestDistanceSquared = std::numeric_limits<double>::infinity();
    const std::size_t count = config_.centerline.size();
    for (std::size_t i = 0; i < count; ++i) {
        const auto& a = config_.centerline[i];
        const auto& b = config_.centerline[(i + 1) % count];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double denominator = dx * dx + dy * dy;
        const double fraction = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / denominator, 0.0, 1.0);
        const double px = a.x + fraction * dx;
        const double py = a.y + fraction * dy;
        const double distanceSquared = (x - px) * (x - px) + (y - py) * (y - py);
        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            best.segment = i;
            best.x = px;
            best.y = py;
            best.s = wrapDistance(cumulative_[i] + fraction * segmentLength_[i], length_);
            const double horizontal = std::hypot(dx, dy);
            best.tangentX = dx / horizontal;
            best.tangentY = dy / horizontal;
            best.lateral = (x - px) * (-best.tangentY) + (y - py) * best.tangentX;
            best.z = a.z + fraction * (b.z - a.z);
            best.banking = a.banking + fraction * (b.banking - a.banking);
            best.tangentZ = (b.z - a.z) / segmentLength_[i];
        }
    }
    best.distance = std::sqrt(bestDistanceSquared);
    return best;
}

Track::Surface Track::surface(double x, double y) const {
    const Projection projection = project(x, y);
    Surface result;
    result.lateral = projection.lateral;
    result.z = projection.z;
    result.banking = projection.banking;
    result.segment = projection.segment;
    result.grip = surfaceGrip(projection.lateral);
    const double grade = std::tan(projection.banking);
    const double leftX = -projection.tangentY;
    const double leftY = projection.tangentX;
    // Road plane crosses the centerline at height z and tilts by banking
    // across the lateral direction; an elevated road also follows the 3D
    // centerline grade along the tangent.
    const double slopeX = grade * leftX;
    const double slopeY = grade * leftY;
    result.height = projection.z + projection.lateral * grade;
    const double inverseNorm = 1.0 / std::sqrt(slopeX * slopeX + slopeY * slopeY + 1.0);
    result.normalX = -slopeX * inverseNorm;
    result.normalY = -slopeY * inverseNorm;
    result.normalZ = inverseNorm;
    return result;
}

bool Track::onTrack(double lateralOffset) const {
    return std::abs(lateralOffset) <= 0.5 * config_.width;
}

bool Track::beyondBarrier(double lateralOffset) const {
    return std::abs(lateralOffset) > barrierLimit();
}

double Track::surfaceGrip(double lateralOffset) const {
    return onTrack(lateralOffset) ? config_.surfaceGrip : config_.offTrackGrip;
}

LapTimer::LapTimer(double trackLength) : trackLength_(trackLength) {
    if (!(std::isfinite(trackLength) && trackLength > 0))
        throw std::invalid_argument("lap timer requires a positive track length");
}

void LapTimer::reset() {
    lastS_ = 0;
    lapStartTime_ = 0;
    currentLapTime_ = 0;
    bestLapTime_ = seededBestLap_;
    laps_ = 0;
    initialized_ = false;
    timing_ = false;
}

void LapTimer::seedBestLap(double lapTime) {
    if (!(std::isfinite(lapTime) && lapTime >= 0.0))
        throw std::invalid_argument("seeded best lap time must be finite and nonnegative");
    seededBestLap_ = lapTime;
    bestLapTime_ = lapTime;
}

LapTimer::Update LapTimer::update(double time, double s, bool valid) {
    if (!std::isfinite(time) || !std::isfinite(s))
        throw std::invalid_argument("lap timer inputs must be finite");
    Update result;
    s = wrapDistance(s, trackLength_);
    if (!valid) {
        initialized_ = false;
        return result;
    }
    if (!initialized_) {
        initialized_ = true;
        lastS_ = s;
        if (!timing_ && s < 0.05 * trackLength_) {
            timing_ = true;
            lapStartTime_ = time;
            currentLapTime_ = 0;
        }
        return result;
    }
    const bool crossedForward = lastS_ > 0.9 * trackLength_ && s < 0.1 * trackLength_;
    const bool crossedBackward = lastS_ < 0.1 * trackLength_ && s > 0.9 * trackLength_;
    if (crossedForward) {
        if (!timing_) {
            timing_ = true;
            lapStartTime_ = time;
        } else {
            const double lapTime = time - lapStartTime_;
            if (lapTime > 0.5) {
                result.lapCompleted = true;
                result.lapTime = lapTime;
                ++laps_;
                if (bestLapTime_ <= 0 || lapTime < bestLapTime_) bestLapTime_ = lapTime;
                lapStartTime_ = time;
            }
        }
    } else if (crossedBackward) {
        result.wrongWay = true;
    }
    lastS_ = s;
    if (timing_) currentLapTime_ = std::max(0.0, time - lapStartTime_);
    return result;
}

} // namespace kinetra
