#pragma once

#include "kinetra/audio.hpp"

#include <algorithm>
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

[[nodiscard]] std::vector<AudioDevice> audioDevices();

class WavePlayer {
public:
    WavePlayer(AudioQueue& source, unsigned device, int blockFrames);
    ~WavePlayer();
    [[nodiscard]] std::uint64_t underruns() const;
    [[nodiscard]] std::uint64_t queueDrains() const;
    [[nodiscard]] double latencyMs() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace kinetra::desktop
