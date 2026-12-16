#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace kinetra {

// Analytic chirp shared by the playback generator and the endpoint-rate template.
inline std::vector<float> playbackProbe(int rate) {
    if (rate < 8000 || rate > 384000) throw std::invalid_argument("unsupported latency probe sample rate");
    constexpr double duration = 0.036;
    std::vector<float> signal(static_cast<std::size_t>(std::lround(duration * rate)));
    for (std::size_t i = 0; i < signal.size(); ++i) {
        const double time = static_cast<double>(i) / rate;
        const double envelope = 0.5 - 0.5 * std::cos(2 * std::numbers::pi * time / duration);
        const double phase = 2 * std::numbers::pi * time * (850 + 0.5 * (2800 - 850) * time / duration);
        signal[i] = static_cast<float>(0.045 * envelope * std::sin(phase));
    }
    return signal;
}

struct PlaybackProbeMatch { std::size_t sample; double correlation; };

inline std::optional<PlaybackProbeMatch> findPlaybackProbe(std::span<const float> audio,
    std::span<const float> probe, std::size_t first, std::size_t last, std::size_t stride) {
    if (probe.empty() || stride == 0 || audio.size() < probe.size()) return {};
    last = std::min(last, audio.size() - probe.size());
    if (first > last) return {};
    const auto strongest = [&](std::size_t begin, std::size_t end, std::size_t sampleStride) {
        double templatePower = 0;
        for (std::size_t i = 0; i < probe.size(); i += sampleStride) templatePower += probe[i] * probe[i];
        PlaybackProbeMatch best{begin, 0};
        if (!(templatePower > 0)) return best;
        for (std::size_t offset = begin; offset <= end; ++offset) {
            double cross = 0, power = 0;
            for (std::size_t i = 0; i < probe.size(); i += sampleStride) {
                const double sample = audio[offset + i];
                cross += sample * probe[i];
                power += sample * sample;
            }
            if (power < 1e-10 * ((probe.size() + sampleStride - 1) / sampleStride)) continue;
            const double score = std::abs(cross) / std::sqrt(power * templatePower);
            if (score > best.correlation) best = {offset, std::min(1.0, score)};
        }
        return best;
    };
    const auto coarse = strongest(first, last, stride);
    if (coarse.correlation < 0.65) return {};
    const auto full = strongest(std::max(first, coarse.sample - std::min(stride, coarse.sample)),
                                std::min(last, coarse.sample + stride), 1);
    if (full.correlation < 0.70) return {};
    return full;
}

} // namespace kinetra
