#pragma once

#include "kinetra/audio.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace kinetra::desktop {

inline constexpr int deviceRate = 48000;
inline constexpr unsigned idleRingFrames = deviceRate * 40 / 1000;
using AudioQueue = AudioRing<16384>;

// Small blocks still have to bridge Windows mixer periods and scheduling jitter.
constexpr unsigned playbackBufferCount(unsigned frames) {
    constexpr unsigned minimumFrames = deviceRate * 32 / 1000;
    return std::max(3u, (minimumFrames + frames - 1) / frames);
}

struct AudioDevice { unsigned id; std::wstring name; };

// Number of frames submitted to the actual output clock, including any
// starvation concealment. A driving session can use this to bound run-ahead.
struct AudioPlaybackClock {
    std::atomic<std::uint64_t> submittedFrames{};
    std::atomic<std::uint64_t> concealedFrames{};
    std::atomic<bool> failed{};
};

struct AudioLatencyStats {
    double meanMs{}, minMs{}, maxMs{};
};

[[nodiscard]] std::vector<AudioDevice> audioDevices();

class WavePlayer {
public:
    WavePlayer(AudioQueue& source, unsigned device, int blockFrames,
               std::shared_ptr<AudioPlaybackClock> clock = {});
    ~WavePlayer();
    [[nodiscard]] std::uint64_t underruns() const;
    [[nodiscard]] std::uint64_t queueDrains() const;
    [[nodiscard]] double latencyMs() const;
    [[nodiscard]] AudioLatencyStats latencyStats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace kinetra::desktop
