#pragma once

#include "kinetra/engine.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace kinetra {

struct AudioFrame { float left{}, right{}; };
struct AudioMix { bool exhaust{true}, intake{true}, mechanical{true}, turbulence{true}; };

enum class ExhaustSource { runner, tailpipe };

// Zero-latency partitioned FFT convolution. The first block of the impulse
// response is applied directly sample by sample; later partitions are
// accumulated in the frequency domain for future output blocks.
class PartitionedConvolver {
public:
    void configure(std::vector<float> impulse, int blockSize);
    void reset();
    [[nodiscard]] float process(float input);
    [[nodiscard]] int blockSize() const { return block_; }
    [[nodiscard]] bool configured() const { return block_ > 0 && fftSize_ > 0; }

private:
    void fft(std::vector<std::complex<float>>& data, bool inverse) const;
    int block_{}, fftSize_{}, partitions_{}, slots_{}, blockIndex_{}, sampleIndex_{};
    int historyPos_{};
    bool needsTail_{};
    std::vector<float> direct_, previousBlock_, currentBlock_, history_, tailBlock_;
    std::vector<int> bitReverse_;
    std::vector<std::complex<float>> twiddle_, spectra_, accumulators_, work_;
};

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

// Inline and boxer even-fire six-cylinder engines use two logical 3-cylinder
// exhaust groups whose pulses must combine evenly into the 3rd-order tone.
[[nodiscard]] inline bool inlineEvenFireLayout(const EngineConfig& config) {
    return config.bankAngle == 0.0 && config.banks.size() == 6;
}
[[nodiscard]] inline bool boxerSixLayout(const EngineConfig& config) {
    return config.bankAngle == 180.0 && config.banks.size() == 6;
}

class Acoustics {
public:
    explicit Acoustics(int sampleRate = 48000, double listenerDistance = 1.65, double listenerOffset = 0,
                       bool twinIntake = false, bool inlineEvenFire = false, bool boxerSix = false);
    // Sample intervals must not exceed 1 / 30000 s.
    AudioFrames update(const EngineState& state, AudioMix layers = {});
    [[nodiscard]] int rate() const { return sampleRate_; }
    void setExhaustSource(ExhaustSource source) { exhaustSource_ = source; }
    [[nodiscard]] ExhaustSource exhaustSource() const { return exhaustSource_; }
    // Loads a mono or stereo PCM/float WAV impulse response, resamples it to
    // the output rate, trims trailing silence and peak-normalizes it.
    void loadImpulseResponse(const std::filesystem::path& path);
    // Restores the deterministic procedural exhaust/cabin impulse response.
    void useProceduralImpulseResponse();

private:
    struct Mode {
        double z1{}, z2{}, feedback{}, decay{}, input{};
        double update(double forcing);
    };
    struct Path { double delay{}, gain{}; };
    struct Butterworth4 {
        double a1{}, a2{}, a3{}, a4{}, gain{};
        double x1{}, x2{}, x3{}, x4{}, y1{}, y2{}, y3{}, y4{};
        void setCutoff(double cutoff, double rate);
        double process(double x);
    };
    struct OrderNotch {
        double re{}, im{}, alpha{};
        void setBandwidth(double bandwidth, double rate) {
            alpha = 1.0 - std::exp(-2.0 * pi * bandwidth / rate);
        }
        double process(double x, double carrier, double carrierSin) {
            re += (x * carrier - re) * alpha;
            im += (-x * carrierSin - im) * alpha;
            return x - 2.0 * (re * carrier - im * carrierSin);
        }
    };
    struct ExhaustChannel {
        std::array<float, 4096> staticDelay{};
        std::array<float, 4096> spatialDelay{};
        std::array<float, 10> jitterHistory{};
        std::array<float, 47> fir{};
        PartitionedConvolver convolver;
        Butterworth4 inputLowpass{}, jitterNoiseFilter{}, airNoiseFilter{};
        int staticWrite{}, spatialWrite{}, jitterWrite{};
        double dc{}, previousInput{}, airNoise{}, jitterNoise{};
        std::uint32_t seed{};
    };
    static constexpr int firLength = 47;
    static constexpr int delayLength = 4096;
    static constexpr int outputDelayLength = 4096;
    AudioFrame sample(const std::array<double, 5>& values, const std::array<double, 4>& speed, AudioMix layers);
    void applyImpulseResponse(std::vector<float> impulse);
    void buildProceduralImpulseResponse();
    int sampleRate_{}, oversampleRate_{};
    bool twinIntake_{};
    ExhaustSource exhaustSource_{ExhaustSource::runner};
    std::uint64_t tick_{};
    std::uint32_t noiseSeed_{0x4bad7159};
    int writeDelay_{}, writeFir_{};
    double previousTime_{}, previousAngle_{}, seatImpulse_{}, previousForce_{}, mechanicalDc_{}, fade_{};
    std::array<double, 4> previousFlow_{}, radiation_{}, turbulence_{}, previousSpeed_{};
    std::array<double, 5> previousSignal_{};
    std::array<double, 2> dc_{};
    std::array<double, 4> gain_{};
    std::array<Mode, 5> modes_{};
    std::array<std::array<Path, 5>, 2> direct_{}, ground_{};
    std::array<std::array<float, delayLength>, 5> delays_{};
    std::array<AudioFrame, firLength> fir_{};
    std::array<double, firLength> taps_{};
    std::array<ExhaustChannel, 2> exhaust_{};
    std::array<std::array<Path, 2>, 2> exhaustDirect_{}, exhaustGround_{};
    std::array<double, 2> bankDelaySeconds_{0.0, 0.00045}, bankGain_{1.0, 0.86};
    std::array<double, 2> previousBankRaw_{}, bankRaw_{}, previousBankFlow_{}, tailpipeRadiation_{};
    std::array<double, 2> exhaustDelaySamples_{};
    std::array<std::array<OrderNotch, 2>, 2> exhaustNotch_{};
    double exhaustLevelPeak_{}, exhaustLevelGain_{};
    double runGate_{}, runHold_{};
    bool runLatched_{}, firstUpdate_{true};
    std::array<Butterworth4, 2> outputLowpass_{};
};

// Temporary master mix switch for the procedural tire-squeal layer. The synth
// and its unit validation remain available while disabled for tuning.
inline constexpr bool tireSquealMixEnabled = false;

// Procedural tire-squeal layer driven by wheel slip and road speed. It is
// renderer-independent and can be mixed with Acoustics::update output.
class TireAudio {
public:
    explicit TireAudio(int sampleRate = 48000);
    void excite(double intensity, double speedMps);
    [[nodiscard]] AudioFrame sample();
    void reset();
    [[nodiscard]] int rate() const { return sampleRate_; }

private:
    int sampleRate_;
    double targetIntensity_{};
    double intensity_{};
    double speed_{};
    double phaseA_{}, phaseB_{}, phaseC_{}, wobblePhase_{};
    std::uint32_t noiseLeft_{0x9e3779b9u};
    std::uint32_t noiseRight_{0x85ebca6bu};
};

// Maps per-wheel relaxed slip ratio/angle and road speed to a 0..1 squeal
// excitation level.
[[nodiscard]] double tireSquealExcitation(const std::array<double, 4>& slipRatio,
                                          const std::array<double, 4>& slipAngle,
                                          double speedMps);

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
