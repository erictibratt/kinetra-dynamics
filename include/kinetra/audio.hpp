#pragma once

#include "kinetra/engine.hpp"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace kinetra {

struct AudioFrame { float left{}, right{}; };
struct AudioMix { bool exhaust{true}, intake{true}, mechanical{true}, turbulence{true}; };

template <std::size_t Capacity>
class AudioRing {
    static_assert(Capacity > 1 && (Capacity & (Capacity - 1)) == 0);
public:
    bool push(AudioFrame frame) {
        const auto write = write_.load(std::memory_order_relaxed);
        if (write - read_.load(std::memory_order_acquire) == Capacity) return false;
        frames_[write & (Capacity - 1)] = frame;
        write_.store(write + 1, std::memory_order_release);
        return true;
    }

    bool pop(AudioFrame& frame) {
        const auto read = read_.load(std::memory_order_relaxed);
        if (read == write_.load(std::memory_order_acquire)) return false;
        frame = frames_[read & (Capacity - 1)];
        read_.store(read + 1, std::memory_order_release);
        return true;
    }

    [[nodiscard]] std::size_t size() const {
        const auto read = read_.load(std::memory_order_acquire);
        return static_cast<std::size_t>(write_.load(std::memory_order_acquire) - read);
    }

private:
    std::array<AudioFrame, Capacity> frames_{};
    alignas(64) std::atomic<std::uint64_t> read_{};
    alignas(64) std::atomic<std::uint64_t> write_{};
};

struct AudioFrames {
    std::array<AudioFrame, 8> values{};
    int count{};
};

class Acoustics {
public:
    explicit Acoustics(int sampleRate = 48000, double listenerDistance = 1.65, double listenerOffset = 0,
                       bool twinIntake = false);
    // Sample intervals must not exceed 1 / 30000 s.
    AudioFrames update(const EngineState& state, AudioMix layers = {});
    [[nodiscard]] int rate() const { return sampleRate_; }

private:
    struct Mode {
        double z1{}, z2{}, feedback{}, decay{}, input{};
        double update(double forcing);
    };
    struct Path { double delay{}, gain{}; };
    static constexpr int firLength = 47;
    static constexpr int delayLength = 4096;
    AudioFrame sample(const std::array<double, 5>& values, const std::array<double, 4>& speed, AudioMix layers);
    int sampleRate_{}, oversampleRate_{};
    bool twinIntake_{};
    std::uint64_t tick_{};
    std::uint32_t noiseSeed_{0x4bad7159};
    int writeDelay_{}, writeFir_{};
    double previousTime_{}, seatImpulse_{}, previousForce_{}, mechanicalDc_{}, fade_{};
    std::array<double, 4> previousFlow_{}, radiation_{}, turbulence_{}, previousSpeed_{};
    std::array<double, 5> previousSignal_{};
    std::array<double, 2> dc_{};
    std::array<double, 4> gain_{};
    std::array<Mode, 5> modes_{};
    std::array<std::array<Path, 5>, 2> direct_{}, ground_{};
    std::array<std::array<float, delayLength>, 5> delays_{};
    std::array<AudioFrame, firLength> fir_{};
    std::array<double, firLength> taps_{};
};

[[nodiscard]] std::int16_t pcm16(float sample);

class WavWriter {
public:
    WavWriter(const std::filesystem::path& path, int rate);
    ~WavWriter();
    void append(AudioFrame frame);
    void finish();

private:
    void word(std::uint32_t value, int bytes);
    std::ofstream out_;
    std::uint32_t frames_{};
    int rate_;
};

} // namespace kinetra
