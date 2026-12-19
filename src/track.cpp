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

void evaluateHermite(double v0, double v1, double m0, double m1, double segmentLength,
                     double fraction, double& value, double& derivative) {
    const double t = fraction;
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    const double h10 = t3 - 2.0 * t2 + t;
    const double h01 = -2.0 * t3 + 3.0 * t2;
    const double h11 = t3 - t2;
    value = h00 * v0 + h10 * segmentLength * m0 + h01 * v1 + h11 * segmentLength * m1;
    const double dh00 = 6.0 * t2 - 6.0 * t;
    const double dh10 = 3.0 * t2 - 4.0 * t + 1.0;
    const double dh01 = -6.0 * t2 + 6.0 * t;
    const double dh11 = 3.0 * t2 - 2.0 * t;
    derivative = (dh00 * v0 + dh01 * v1) / std::max(segmentLength, 1e-12)
        + dh10 * m0 + dh11 * m1;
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
    elevationSlope_.assign(count, 0.0);
    bankingSlope_.assign(count, 0.0);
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
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t previous = (i + count - 1) % count;
        const std::size_t next = (i + 1) % count;
        const double span = segmentLength_[previous] + segmentLength_[i];
        if (!(span > 1e-12)) continue;
        elevationSlope_[i] = (config_.centerline[next].z - config_.centerline[previous].z) / span;
        bankingSlope_[i] = (config_.centerline[next].banking
                            - config_.centerline[previous].banking) / span;
    }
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
    const std::size_t next = (segment + 1) % config_.centerline.size();
    double elevationDerivative = 0.0;
    double bankingDerivative = 0.0;
    evaluateHermite(a.z, b.z, elevationSlope_[segment], elevationSlope_[next],
                    segmentLength_[segment], fraction, result.z, elevationDerivative);
    evaluateHermite(a.banking, b.banking, bankingSlope_[segment], bankingSlope_[next],
                    segmentLength_[segment], fraction, result.banking, bankingDerivative);
    const double horizontal = std::hypot(b.x - a.x, b.y - a.y);
    result.tangentX = (b.x - a.x) / horizontal;
    result.tangentY = (b.y - a.y) / horizontal;
    result.tangentZ = elevationDerivative;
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
            const std::size_t next = (i + 1) % count;
            double elevationDerivative = 0.0, bankingDerivative = 0.0;
            evaluateHermite(a.z, b.z, elevationSlope_[i], elevationSlope_[next],
                            segmentLength_[i], fraction, best.z, elevationDerivative);
            evaluateHermite(a.banking, b.banking, bankingSlope_[i], bankingSlope_[next],
                            segmentLength_[i], fraction, best.banking, bankingDerivative);
            best.tangentZ = elevationDerivative;
        }
    }
    best.distance = std::sqrt(bestDistanceSquared);
    return best;
}

Track::Projection Track::projectNear(double x, double y, std::size_t hintSegment,
                                     std::size_t& usedSegment) const {
    if (!std::isfinite(x) || !std::isfinite(y))
        throw std::invalid_argument("track projection point must be finite");
    const std::size_t count = config_.centerline.size();
    if (hintSegment >= count) {
        Projection full = project(x, y);
        usedSegment = full.segment;
        return full;
    }
    constexpr int radius = 3;
    Projection best;
    double bestDistanceSquared = std::numeric_limits<double>::infinity();
    int bestOffset = 0;
    for (int offset = -radius; offset <= radius; ++offset) {
        long long rawIndex = static_cast<long long>(hintSegment) + offset;
        rawIndex %= static_cast<long long>(count);
        if (rawIndex < 0) rawIndex += static_cast<long long>(count);
        const std::size_t i = static_cast<std::size_t>(rawIndex);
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
            bestOffset = offset;
            best.segment = i;
            best.x = px;
            best.y = py;
            best.s = wrapDistance(cumulative_[i] + fraction * segmentLength_[i], length_);
            const double horizontal = std::hypot(dx, dy);
            best.tangentX = dx / horizontal;
            best.tangentY = dy / horizontal;
            best.lateral = (x - px) * (-best.tangentY) + (y - py) * best.tangentX;
            const std::size_t next = (i + 1) % count;
            double elevationDerivative = 0.0, bankingDerivative = 0.0;
            evaluateHermite(a.z, b.z, elevationSlope_[i], elevationSlope_[next],
                            segmentLength_[i], fraction, best.z, elevationDerivative);
            evaluateHermite(a.banking, b.banking, bankingSlope_[i], bankingSlope_[next],
                            segmentLength_[i], fraction, best.banking, bankingDerivative);
            best.tangentZ = elevationDerivative;
        }
    }
    if (bestOffset <= -radius || bestOffset >= radius) {
        Projection full = project(x, y);
        usedSegment = full.segment;
        return full;
    }
    usedSegment = best.segment;
    best.distance = std::sqrt(bestDistanceSquared);
    return best;
}

Track::Surface Track::surface(double x, double y) const {
    const Projection projection = project(x, y);
    return surface(projection, x, y);
}

Track::Surface Track::surface(const Projection& projection, double x, double y) const {
    if (!std::isfinite(x) || !std::isfinite(y))
        throw std::invalid_argument("track surface point must be finite");
    Surface result;
    result.lateral = projection.lateral;
    result.z = projection.z;
    result.banking = projection.banking;
    result.segment = projection.segment;
    result.grip = surfaceGrip(projection.lateral);
    // tangentZ is dz / ds_3D; convert to grade dz / ds_horizontal along the
    // horizontal centerline tangent using the segment's ds_3D / ds_horizontal
    // ratio. The road plane then has both a lateral banking cross-slope and a
    // longitudinal centerline grade:
    //   h = z_proj + grade_long * longitudinalOffset + tan(banking) * lateral.
    const std::size_t count = config_.centerline.size();
    const auto& segA = config_.centerline[projection.segment % count];
    const auto& segB = config_.centerline[(projection.segment + 1) % count];
    const double segmentHorizontal = std::hypot(segB.x - segA.x, segB.y - segA.y);
    const double arcRatio = segmentHorizontal > 1e-12
        ? segmentLength_[projection.segment % count] / segmentHorizontal : 1.0;
    const double tangentZ = std::clamp(projection.tangentZ, -0.98, 0.98);
    const double gradeLong = tangentZ * arcRatio;
    const double gradeLat = std::tan(projection.banking);
    const double leftX = -projection.tangentY;
    const double leftY = projection.tangentX;
    const double longitudinal = (x - projection.x) * projection.tangentX
        + (y - projection.y) * projection.tangentY;
    const double slopeX = gradeLong * projection.tangentX + gradeLat * leftX;
    const double slopeY = gradeLong * projection.tangentY + gradeLat * leftY;
    result.height = projection.z + gradeLong * longitudinal + gradeLat * projection.lateral;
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
