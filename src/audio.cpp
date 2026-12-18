#include "kinetra/audio.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace kinetra {
namespace {

constexpr double soundSpeed = 343.2;
constexpr double airDensity = atmosphere / (gasR * roomTemperature);
constexpr double pi2 = 2 * pi;
constexpr double runnerReference = 0.48;
constexpr double tailReference = 1.24;
constexpr double exhaustMaxIrSeconds = 0.20;
constexpr double exhaustLevelTarget = 0.30;
constexpr double exhaustMinGain = 1e-9;
constexpr double exhaustMaxGain = 8.0;
constexpr double engineInputCutoff = 1900.0;
constexpr double airNoiseCutoff = 2000.0;
constexpr double jitterCutoff = 10000.0;
constexpr double jitterScale = 0.6;

double sinc(double x) { return x == 0 ? 1 : std::sin(pi2 * 0.5 * x) / (pi2 * 0.5 * x); }
double hannWindow(double x) { return 0.5 + 0.5 * std::cos(pi * std::clamp(x, -1.0, 1.0)); }

std::uint16_t le16(const std::vector<unsigned char>& bytes, std::size_t offset) {
    return static_cast<std::uint16_t>(bytes[offset] | (bytes[offset + 1] << 8));
}
std::uint32_t le32(const std::vector<unsigned char>& bytes, std::size_t offset) {
    return static_cast<std::uint32_t>(bytes[offset]) |
           (static_cast<std::uint32_t>(bytes[offset + 1]) << 8) |
           (static_cast<std::uint32_t>(bytes[offset + 2]) << 16) |
           (static_cast<std::uint32_t>(bytes[offset + 3]) << 24);
}

struct WavData {
    int rate{};
    std::vector<float> samples;
};

WavData readWav(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open impulse response WAV");
    in.seekg(0, std::ios::end);
    const auto size = in.tellg();
    if (size < 12 || size > 128 * 1024 * 1024) throw std::runtime_error("invalid impulse response WAV size");
    in.seekg(0, std::ios::beg);
    std::vector<unsigned char> bytes(static_cast<std::size_t>(size));
    in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (!in) throw std::runtime_error("cannot read impulse response WAV");
    if (std::memcmp(bytes.data(), "RIFF", 4) != 0 || std::memcmp(bytes.data() + 8, "WAVE", 4) != 0)
        throw std::runtime_error("impulse response is not a RIFF/WAVE file");
    std::uint16_t format{}, channels{}, bits{};
    std::uint32_t rate{};
    std::size_t dataOffset{}, dataSize{};
    for (std::size_t pos = 12; pos + 8 <= bytes.size();) {
        const auto chunkSize = static_cast<std::size_t>(le32(bytes, pos + 4));
        const std::size_t body = pos + 8;
        if (body + chunkSize > bytes.size()) throw std::runtime_error("truncated WAV chunk");
        if (std::memcmp(bytes.data() + pos, "fmt ", 4) == 0) {
            if (chunkSize < 16) throw std::runtime_error("truncated WAV format chunk");
            format = le16(bytes, body);
            channels = le16(bytes, body + 2);
            rate = le32(bytes, body + 4);
            bits = le16(bytes, body + 14);
        } else if (std::memcmp(bytes.data() + pos, "data", 4) == 0) {
            dataOffset = body;
            dataSize = chunkSize;
        }
        pos = body + chunkSize + (chunkSize & 1u);
    }
    if (rate == 0 || channels < 1 || channels > 2 || (format != 1 && format != 3) ||
        !(bits == 8 || bits == 16 || bits == 24 || bits == 32) || (format == 3 && bits != 32) ||
        dataOffset == 0 || dataSize == 0)
        throw std::runtime_error("unsupported impulse response WAV format");
    const std::size_t frameBytes = static_cast<std::size_t>(channels) * (bits / 8);
    const std::size_t frames = dataSize / frameBytes;
    if (frames == 0) throw std::runtime_error("empty impulse response WAV");
    WavData result;
    result.rate = static_cast<int>(rate);
    result.samples.resize(frames);
    for (std::size_t frame = 0; frame < frames; ++frame) {
        double mixed = 0;
        for (std::uint16_t channel = 0; channel < channels; ++channel) {
            const auto offset = dataOffset + frame * frameBytes + channel * (bits / 8);
            double value = 0;
            if (format == 3) {
                float f{};
                std::memcpy(&f, bytes.data() + offset, sizeof(f));
                if (!std::isfinite(f)) throw std::runtime_error("non-finite float sample in impulse response");
                value = f;
            } else if (bits == 8) {
                value = (static_cast<int>(bytes[offset]) - 128) / 128.0;
            } else if (bits == 16) {
                value = static_cast<std::int16_t>(le16(bytes, offset)) / 32768.0;
            } else if (bits == 24) {
                const std::int32_t raw = static_cast<std::int32_t>(bytes[offset]) |
                    (static_cast<std::int32_t>(bytes[offset + 1]) << 8) |
                    (static_cast<std::int32_t>(bytes[offset + 2]) << 16);
                const std::int32_t signedRaw = (raw & 0x800000) ? (raw | ~0xFFFFFF) : raw;
                value = signedRaw / 8388608.0;
            } else {
                const std::uint32_t raw = le32(bytes, offset);
                std::int32_t signedRaw{};
                std::memcpy(&signedRaw, &raw, sizeof(signedRaw));
                value = signedRaw / 2147483648.0;
            }
            mixed += value;
        }
        result.samples[frame] = static_cast<float>(mixed / channels);
    }
    return result;
}

std::vector<float> resampleImpulse(const std::vector<float>& input, int sourceRate, int targetRate) {
    if (sourceRate == targetRate) return input;
    const std::size_t outputSize = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(static_cast<double>(input.size()) * targetRate / sourceRate)));
    std::vector<float> output(outputSize);
    const double ratio = static_cast<double>(sourceRate) / targetRate;
    const double cutoff = std::min(1.0, static_cast<double>(targetRate) / sourceRate);
    constexpr int halfTaps = 16;
    for (std::size_t i = 0; i < outputSize; ++i) {
        const double position = i * ratio;
        const auto center = static_cast<int>(std::floor(position));
        const double fraction = position - center;
        double sum = 0, weightSum = 0;
        for (int k = -halfTaps + 1; k <= halfTaps; ++k) {
            const auto index = center + k;
            if (index < 0 || index >= static_cast<int>(input.size())) continue;
            const double x = k - fraction;
            const double weight = cutoff * sinc(cutoff * x) * hannWindow(x / halfTaps);
            sum += input[static_cast<std::size_t>(index)] * weight;
            weightSum += weight;
        }
        output[i] = weightSum != 0 ? static_cast<float>(sum / weightSum) : 0;
    }
    return output;
}

double softLimit(double x) {
    constexpr double knee = 0.82, ceiling = 0.97;
    const double a = std::abs(x);
    if (a <= knee) return x;
    const double sign = x < 0 ? -1.0 : 1.0;
    return sign * (knee + (ceiling - knee) * std::tanh((a - knee) / (ceiling - knee)));
}

template <std::size_t N>
double readRing(const std::array<float, N>& ring, int write, double delay) {
    static_assert(N > 1 && (N & (N - 1)) == 0);
    if (delay < 1.0) delay = 1.0;
    const int whole = static_cast<int>(std::floor(delay));
    const double fraction = delay - whole;
    const int mask = static_cast<int>(N - 1);
    const int first = (write - whole) & mask;
    const int second = (write - whole - 1) & mask;
    return (1 - fraction) * ring[static_cast<std::size_t>(first)] + fraction * ring[static_cast<std::size_t>(second)];
}

} // namespace

void PartitionedConvolver::fft(std::vector<std::complex<float>>& data, bool inverse) const {
    const int n = fftSize_;
    for (int i = 0; i < n; ++i) {
        const int j = bitReverse_[static_cast<std::size_t>(i)];
        if (i < j) std::swap(data[static_cast<std::size_t>(i)], data[static_cast<std::size_t>(j)]);
    }
    for (int len = 2; len <= n; len <<= 1) {
        const int half = len >> 1;
        const int step = n / len;
        for (int start = 0; start < n; start += len) {
            for (int j = 0; j < half; ++j) {
                auto w = twiddle_[static_cast<std::size_t>(j * step)];
                if (inverse) w = std::conj(w);
                const auto u = data[static_cast<std::size_t>(start + j)];
                const auto v = data[static_cast<std::size_t>(start + j + half)] * w;
                data[static_cast<std::size_t>(start + j)] = u + v;
                data[static_cast<std::size_t>(start + j + half)] = u - v;
            }
        }
    }
    if (inverse) {
        const float scale = 1.0f / static_cast<float>(n);
        for (auto& value : data) value *= scale;
    }
}

void PartitionedConvolver::configure(std::vector<float> impulse, int blockSize) {
    if (blockSize < 2 || (blockSize & (blockSize - 1)) != 0)
        throw std::invalid_argument("partitioned convolution block size must be a power of two");
    if (impulse.empty()) throw std::invalid_argument("impulse response cannot be empty");
    block_ = blockSize;
    fftSize_ = block_ * 2;
    partitions_ = static_cast<int>((impulse.size() + block_ - 1) / block_);
    slots_ = std::max(1, partitions_);
    needsTail_ = partitions_ > 1;
    direct_.assign(static_cast<std::size_t>(block_), 0.0f);
    for (int i = 0; i < block_ && i < static_cast<int>(impulse.size()); ++i)
        direct_[static_cast<std::size_t>(i)] = impulse[static_cast<std::size_t>(i)];
    previousBlock_.assign(static_cast<std::size_t>(block_), 0.0f);
    currentBlock_.assign(static_cast<std::size_t>(block_), 0.0f);
    history_.assign(static_cast<std::size_t>(block_), 0.0f);
    tailBlock_.assign(static_cast<std::size_t>(block_), 0.0f);
    work_.assign(static_cast<std::size_t>(fftSize_), {});
    accumulators_.assign(static_cast<std::size_t>(slots_) * fftSize_, {});
    spectra_.clear();
    twiddle_.resize(static_cast<std::size_t>(fftSize_ / 2));
    for (int i = 0; i < fftSize_ / 2; ++i)
        twiddle_[static_cast<std::size_t>(i)] = std::polar(1.0f, static_cast<float>(-pi2 * i / fftSize_));
    bitReverse_.assign(static_cast<std::size_t>(fftSize_), 0);
    int bits = 0;
    while ((1 << bits) < fftSize_) ++bits;
    for (int i = 0; i < fftSize_; ++i) {
        int reversed = 0;
        for (int b = 0; b < bits; ++b) if (i & (1 << b)) reversed |= 1 << (bits - 1 - b);
        bitReverse_[static_cast<std::size_t>(i)] = reversed;
    }
    if (needsTail_) {
        spectra_.assign(static_cast<std::size_t>(partitions_ - 1) * fftSize_, {});
        for (int partition = 1; partition < partitions_; ++partition) {
            std::fill(work_.begin(), work_.end(), std::complex<float>{});
            const std::size_t base = static_cast<std::size_t>(partition) * block_;
            for (int j = 0; j < block_; ++j) {
                const std::size_t index = base + static_cast<std::size_t>(j);
                if (index < impulse.size()) work_[static_cast<std::size_t>(j)] = impulse[index];
            }
            fft(work_, false);
            const std::size_t destination = static_cast<std::size_t>(partition - 1) * fftSize_;
            for (int j = 0; j < fftSize_; ++j)
                spectra_[destination + static_cast<std::size_t>(j)] = work_[static_cast<std::size_t>(j)];
        }
    }
    reset();
}

void PartitionedConvolver::reset() {
    if (!configured()) return;
    blockIndex_ = sampleIndex_ = historyPos_ = 0;
    std::fill(previousBlock_.begin(), previousBlock_.end(), 0.0f);
    std::fill(currentBlock_.begin(), currentBlock_.end(), 0.0f);
    std::fill(history_.begin(), history_.end(), 0.0f);
    std::fill(tailBlock_.begin(), tailBlock_.end(), 0.0f);
    std::fill(accumulators_.begin(), accumulators_.end(), std::complex<float>{});
    std::fill(work_.begin(), work_.end(), std::complex<float>{});
}

float PartitionedConvolver::process(float input) {
    if (!configured()) return input;
    if (sampleIndex_ == 0 && needsTail_) {
        const int slot = blockIndex_ % slots_;
        auto* accumulator = accumulators_.data() + static_cast<std::size_t>(slot) * fftSize_;
        for (int i = 0; i < fftSize_; ++i) work_[static_cast<std::size_t>(i)] = accumulator[i];
        fft(work_, true);
        for (int m = 0; m < block_; ++m)
            tailBlock_[static_cast<std::size_t>(m)] = work_[static_cast<std::size_t>(block_ + m)].real();
        for (int i = 0; i < fftSize_; ++i) accumulator[i] = {};
    }
    history_[static_cast<std::size_t>(historyPos_)] = input;
    double direct = 0;
    int position = historyPos_;
    for (int j = 0; j < block_; ++j) {
        direct += static_cast<double>(direct_[static_cast<std::size_t>(j)]) * history_[static_cast<std::size_t>(position)];
        if (--position < 0) position = block_ - 1;
    }
    historyPos_ = (historyPos_ + 1) % block_;
    const double output = direct + tailBlock_[static_cast<std::size_t>(sampleIndex_)];
    currentBlock_[static_cast<std::size_t>(sampleIndex_)] = input;
    if (++sampleIndex_ == block_) {
        for (int i = 0; i < block_; ++i) {
            work_[static_cast<std::size_t>(i)] = previousBlock_[static_cast<std::size_t>(i)];
            work_[static_cast<std::size_t>(block_ + i)] = currentBlock_[static_cast<std::size_t>(i)];
        }
        fft(work_, false);
        if (needsTail_) {
            for (int partition = 1; partition < partitions_; ++partition) {
                const int slot = (blockIndex_ + partition) % slots_;
                auto* accumulator = accumulators_.data() + static_cast<std::size_t>(slot) * fftSize_;
                const auto* filter = spectra_.data() + static_cast<std::size_t>(partition - 1) * fftSize_;
                for (int i = 0; i < fftSize_; ++i)
                    accumulator[i] += work_[static_cast<std::size_t>(i)] * filter[i];
            }
        }
        previousBlock_ = currentBlock_;
        sampleIndex_ = 0;
        ++blockIndex_;
    }
    return static_cast<float>(output);
}

Acoustics::Acoustics(int sampleRate, double listenerDistance, double listenerOffset, bool twinIntake,
                     bool inlineEvenFire, bool boxerSix)
    : sampleRate_(sampleRate), oversampleRate_(2 * sampleRate), twinIntake_(twinIntake) {
    if (sampleRate != 48000 && sampleRate != 96000) throw std::invalid_argument("audio supports 48 or 96 kHz");
    if (!(listenerDistance > 0.3 && listenerDistance < 5.2 && std::abs(listenerOffset) < 2))
        throw std::invalid_argument("listener outside supported position");
    if (inlineEvenFire || boxerSix) {
        // A V8-style asymmetric bank delay/gain turns interleaved six-cylinder
        // exhaust pulses into a 3-cylinder half-order warble. Keep both groups
        // equal and close together so they merge into a smooth 3rd-order tone.
        bankDelaySeconds_ = {0.0, 0.0};
        bankGain_ = {1.0, 1.0};
    }
    const std::array sourceX = boxerSix
        ? std::array{-0.28, 0.28, twinIntake ? -0.29 : 0.0, 0.29, 0.0}
        : inlineEvenFire
        ? std::array{-0.22, 0.22, twinIntake ? -0.29 : 0.0, 0.29, 0.0}
        : std::array{-0.42, 0.42, twinIntake ? -0.29 : 0.0, 0.29, 0.0};
    const std::array sourceHeight{0.29, 0.29, 0.63, 0.63, 0.44};
    for (int ear = 0; ear < 2; ++ear) {
        const double earX = listenerOffset + (ear == 0 ? -0.0875 : 0.0875);
        for (int source = 0; source < 5; ++source) {
            const double distance = std::hypot(listenerDistance, earX - sourceX[source]);
            const double d = std::hypot(distance, 1.18 - sourceHeight[source]);
            const double reflected = std::hypot(distance, 1.18 + sourceHeight[source]);
            direct_[ear][source] = {d / soundSpeed * oversampleRate_, airDensity / (4 * pi * d)};
            ground_[ear][source] = {reflected / soundSpeed * oversampleRate_, 0.23 * airDensity / (4 * pi * reflected)};
        }
    }
    for (int ear = 0; ear < 2; ++ear) {
        for (int bank = 0; bank < 2; ++bank) {
            const auto convert = [&](const Path& path) {
                return Path{path.delay * sampleRate_ / oversampleRate_ + bankDelaySeconds_[bank] * sampleRate_,
                            path.gain * bankGain_[bank]};
            };
            exhaustDirect_[ear][bank] = convert(direct_[ear][bank]);
            exhaustGround_[ear][bank] = convert(ground_[ear][bank]);
        }
    }
    const std::array frequencies{410.0, 870.0, 1470.0, 2410.0, 3850.0};
    const std::array quality{5.0, 7.0, 8.0, 10.0, 12.0};
    const std::array weights{0.0012, 0.0010, 0.0007, 0.00034, 0.00020};
    for (int i = 0; i < static_cast<int>(modes_.size()); ++i) {
        const double frequency = frequencies[i];
        const double radius = std::exp(-pi * frequency / (quality[i] * oversampleRate_));
        modes_[i] = {0, 0, 2 * radius * std::cos(pi2 * frequency / oversampleRate_),
                     radius * radius, weights[i] * (1 - radius)};
    }
    double sum = 0;
    constexpr double cutoff = 0.205;
    for (int i = 0; i < firLength; ++i) {
        const double center = i - (firLength - 1) / 2.0;
        const double taper = 0.42 - 0.5 * std::cos(pi2 * i / (firLength - 1))
                                + 0.08 * std::cos(2 * pi2 * i / (firLength - 1));
        taps_[i] = 2 * cutoff * sinc(2 * cutoff * center) * taper;
        sum += taps_[i];
    }
    for (auto& tap : taps_) tap /= sum;
    for (int ear = 0; ear < 2; ++ear) {
        outputLowpass_[ear].setCutoff(0.45 * sampleRate_, sampleRate_);
        for (auto& notch : exhaustNotch_[ear]) notch.setBandwidth(2.0, sampleRate_);
    }
    exhaust_[0].seed = 0x1f123bb5u;
    exhaust_[1].seed = 0x6a09e667u;
    for (auto& channel : exhaust_) {
        channel.inputLowpass.setCutoff(engineInputCutoff, sampleRate_);
        channel.jitterNoiseFilter.setCutoff(jitterCutoff, sampleRate_);
        channel.airNoiseFilter.setCutoff(airNoiseCutoff, sampleRate_);
    }
    buildProceduralImpulseResponse();
}

void Acoustics::applyImpulseResponse(std::vector<float> impulse) {
    if (impulse.empty()) throw std::invalid_argument("impulse response cannot be empty");
    const std::size_t maxLength = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(exhaustMaxIrSeconds * sampleRate_)));
    if (impulse.size() > maxLength) impulse.resize(maxLength);
    const int blockSize = sampleRate_ == 48000 ? 128 : 256;
    for (auto& channel : exhaust_) channel.convolver.configure(impulse, blockSize);
}

void Acoustics::buildProceduralImpulseResponse() {
    const std::size_t length = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(0.18 * sampleRate_)));
    std::vector<float> impulse(length, 0.0f);
    struct Mode { double frequency, decay, amplitude, phase; };
    constexpr std::array<Mode, 23> modes{{
        {88.0, 0.020, 0.19894, 0.0}, {112.0, 0.018, 0.25578, 0.4},
        {150.0, 0.015, 0.12789, 1.1}, {186.0, 0.014, 0.31262, 0.2},
        {218.0, 0.013, 0.14210, 1.7}, {247.0, 0.014, 0.42630, 0.9},
        {285.0, 0.013, 0.61818, 2.1}, {326.0, 0.010, 0.16364, 0.5},
        {430.0, 0.015, 1.00000, 1.3}, {565.0, 0.006, 0.14087, 2.5},
        {634.0, 0.010, 0.56346, 0.8}, {702.0, 0.008, 0.48297, 1.9},
        {830.0, 0.005, 0.14087, 0.1}, {1007.0, 0.009, 0.64897, 2.8},
        {1150.0, 0.005, 0.19968, 1.4}, {1400.0, 0.004, 0.24960, 0.3},
        {1800.0, 0.003, 0.19968, 2.0}, {2400.0, 0.0025, 0.43351, 1.1},
        {3300.0, 0.002, 0.37158, 0.6}, {4500.0, 0.0016, 0.45553, 2.5},
        {6200.0, 0.0012, 0.31887, 0.9}, {8500.0, 0.0009, 0.24950, 1.7},
        {11500.0, 0.0007, 0.17011, 0.4},
    }};
    const std::size_t fade = std::min<std::size_t>(
        length, static_cast<std::size_t>(std::max(1, static_cast<int>(std::llround(0.01 * sampleRate_)))));
    double peak = 0;
    for (std::size_t i = 0; i < length; ++i) {
        const double t = static_cast<double>(i) / sampleRate_;
        double value = 0;
        for (const auto& mode : modes)
            value += mode.amplitude * std::exp(-t / mode.decay)
                   * std::sin(pi2 * mode.frequency * t + mode.phase);
        value += 0.30 * std::exp(-t / 0.0009) * std::sin(pi2 * 1800.0 * t);
        value *= 1.0 - std::exp(-t / 0.00015);
        if (i >= length - fade) {
            const double k = static_cast<double>(length - 1 - i);
            value *= 0.5 - 0.5 * std::cos(pi * k / fade);
        }
        impulse[i] = static_cast<float>(value);
        peak = std::max(peak, std::abs(value));
    }
    if (peak > 0) for (auto& sample : impulse) sample = static_cast<float>(sample / peak);
    applyImpulseResponse(std::move(impulse));
}

void Acoustics::useProceduralImpulseResponse() {
    buildProceduralImpulseResponse();
}

void Acoustics::loadImpulseResponse(const std::filesystem::path& path) {
    auto wav = readWav(path);
    auto samples = resampleImpulse(wav.samples, wav.rate, sampleRate_);
    std::size_t last = samples.size();
    constexpr float silence = 1e-4f;
    while (last > 1 && std::abs(samples[last - 1]) <= silence) --last;
    samples.resize(last);
    float peak = 0;
    for (const auto sample : samples) peak = std::max(peak, std::abs(sample));
    if (!(peak > 1e-7f) || !std::isfinite(peak)) throw std::runtime_error("impulse response is silent or invalid");
    for (auto& sample : samples) sample /= peak;
    applyImpulseResponse(std::move(samples));
}

void Acoustics::Butterworth4::setCutoff(double cutoff, double rate) {
    const double f = std::tan(pi * cutoff / rate);
    const double f2 = f * f, f3 = f2 * f, f4 = f2 * f2;
    const double m = -2.0 * std::cos(5.0 * pi / 8.0);
    const double n = -2.0 * std::cos(7.0 * pi / 8.0);
    const double a0 = 1.0 + (m + n) * f + (2.0 + n * m) * f2 + (m + n) * f3 + f4;
    a1 = (-4.0 - 2.0 * (n + m) * f + 2.0 * (m + n) * f3 + 4.0 * f4) / a0;
    a2 = (6.0 - 2.0 * (2.0 + m * n) * f2 + 6.0 * f4) / a0;
    a3 = (-4.0 + 2.0 * (m + n) * f - 2.0 * (m + n) * f3 + 4.0 * f4) / a0;
    a4 = (1.0 - (n + m) * f + (2.0 + m * n) * f2 - (m + n) * f3 + f4) / a0;
    gain = f4 / a0;
    x1 = x2 = x3 = x4 = y1 = y2 = y3 = y4 = 0;
}

double Acoustics::Butterworth4::process(double x) {
    const double y = gain * (x + 4 * x1 + 6 * x2 + 4 * x3 + x4)
                   - a1 * y1 - a2 * y2 - a3 * y3 - a4 * y4;
    x4 = x3; x3 = x2; x2 = x1; x1 = x;
    y4 = y3; y3 = y2; y2 = y1; y1 = y;
    return y;
}

double Acoustics::Mode::update(double forcing) {
    const double current = forcing * input + feedback * z1 - decay * z2;
    z2 = z1;
    z1 = current;
    return current;
}

AudioFrame Acoustics::sample(const std::array<double, 5>& values, const std::array<double, 4>& speed, AudioMix layers) {
    const std::array target{layers.exhaust ? 1.0 : 0.0, layers.intake ? 1.0 : 0.0,
                            layers.mechanical ? 1.0 : 0.0, layers.turbulence ? 1.0 : 0.0};
    for (int i = 0; i < 4; ++i) gain_[i] += (target[i] - gain_[i]) * (75.0 / oversampleRate_);
    const int intakeSources = twinIntake_ ? 2 : 1;
    for (int s = 0; s < intakeSources; ++s) {
        const int i = 2 + s;
        noiseSeed_ ^= noiseSeed_ << 13;
        noiseSeed_ ^= noiseSeed_ >> 17;
        noiseSeed_ ^= noiseSeed_ << 5;
        const double excitation = static_cast<double>(noiseSeed_) / 2147483648.0 - 1.0;
        const double velocity = std::abs(speed[i]);
        const double cutoff = std::min(5500.0, 120 + 21 * velocity);
        const double weight = (pi2 * cutoff) / (oversampleRate_ + pi2 * cutoff);
        turbulence_[i] += (excitation - turbulence_[i]) * weight;
        const double strength = 0.0025 * velocity * velocity;
        delays_[i][writeDelay_] = static_cast<float>(values[i] * gain_[1] + gain_[3] * strength * turbulence_[i]);
    }
    double structural = 0;
    for (auto& mode : modes_) structural += mode.update(values[4] + seatImpulse_);
    seatImpulse_ *= 0.32;
    delays_[4][writeDelay_] = static_cast<float>(structural * gain_[2]);
    auto arrival = [&](int source, Path path) {
        const auto index = static_cast<int>(path.delay);
        const auto weight = path.delay - index;
        const auto& samples = delays_[source];
        return path.gain * ((1 - weight) * samples[(writeDelay_ - index) & (delayLength - 1)]
                                     + weight * samples[(writeDelay_ - index - 1) & (delayLength - 1)]);
    };
    const auto channel = [&](int ear) {
        double signal = 0;
        for (int s = 0; s < intakeSources; ++s) {
            const int source = 2 + s;
            signal += arrival(source, direct_[ear][source]) + arrival(source, ground_[ear][source]);
        }
        signal += arrival(4, direct_[ear][4]) + arrival(4, ground_[ear][4]);
        dc_[ear] += (signal - dc_[ear]) * (pi2 * 14 / oversampleRate_);
        const double value = (signal - dc_[ear]) * 0.016 * fade_;
        return static_cast<float>(value / std::sqrt(1 + 0.65 * value * value));
    };
    fade_ = std::min(1.0, fade_ + 75.0 / oversampleRate_);
    const AudioFrame stereo{channel(0), channel(1)};
    writeDelay_ = (writeDelay_ + 1) & (delayLength - 1);
    return stereo;
}

AudioFrames Acoustics::update(const EngineState& state, AudioMix layers) {
    const double dt = state.time - previousTime_;
    if (!(dt > 0 && dt < 1.01 / 30000))
        throw std::invalid_argument("audio requires monotonic, CFL-resolution source timestamps");
    double angleDelta = state.angle - previousAngle_;
    if (angleDelta < -0.5 * cycle) angleDelta += cycle;
    if (angleDelta > 0.5 * cycle) angleDelta -= cycle;
    const std::array flows{0.0, 0.0,
                           twinIntake_ ? state.inletFlow[0] : state.intakeFlow,
                           twinIntake_ ? state.inletFlow[1] : 0.0};
    const std::array speeds{0.0, 0.0,
                            twinIntake_ ? state.inletVelocity[0] : state.intakeVelocity,
                            twinIntake_ ? state.inletVelocity[1] : 0.0};
    const int gasSources = twinIntake_ ? 4 : 3;
    std::array<double, 5> signals{};
    for (int i = 2; i < gasSources; ++i) {
        const double derivative = (flows[i] - previousFlow_[i]) / dt;
        // Outlet diffraction and the limited near-field bandwidth approximate
        // finite-aperture radiation. The primary signal is dQ/dt of a monopole.
        const double k = pi2 * (i >= 2 ? 4700 : 6800) * dt;
        radiation_[i] += (derivative - radiation_[i]) * (k / (1 + k));
        signals[i] = radiation_[i];
    }
    mechanicalDc_ += (state.mechanicalForce - mechanicalDc_) * (dt * 120);
    signals[4] = 0.06 * (state.mechanicalForce - mechanicalDc_)
               + 0.000012 * (state.mechanicalForce - previousForce_) / dt;
    previousForce_ = state.mechanicalForce;
    if (state.valveSeatVelocity > 0) seatImpulse_ += 8 * state.valveSeatVelocity;

    // Do not let the exhaust leveler broadcast starter cranking / low-RPM
    // pumping chatter. Wait until the engine has caught, then fade the
    // running exhaust in smoothly. If the first state is already running
    // (steady-state tests or warm sessions), open immediately.
    const double rpmNow = std::abs(state.rpm());
    if (firstUpdate_) {
        firstUpdate_ = false;
        if (rpmNow > 750.0) {
            runLatched_ = true;
            runGate_ = 1.0;
        }
    }
    if (!runLatched_) {
        if (rpmNow > 750.0) {
            runHold_ += dt;
            if (runHold_ >= 0.18) runLatched_ = true;
        } else {
            runHold_ = 0.0;
        }
    }
    if (runLatched_) runGate_ = std::min(1.0, runGate_ + dt / 0.28);

    const int cylinderCount = std::clamp(state.cylinderCount, 1, EngineState::maxAcousticCylinders);
    const double runnerLength = state.exhaustRunnerLength > 0 ? state.exhaustRunnerLength : runnerReference;
    const double tailLength = state.exhaustTailLength > 0 ? state.exhaustTailLength : tailReference;
    if (exhaustSource_ == ExhaustSource::runner) {
        const double attenuation = std::clamp(std::abs(state.rpm()) / 40.0, 0.0, 1.0);
        const double attenuation3 = attenuation * attenuation * attenuation;
        const double length = runnerLength + tailLength;
        const double scale = attenuation3 * 1600.0 / (cylinderCount * length * length) * 1e-7;
        std::array<double, 2> sum{};
        for (int i = 0; i < cylinderCount; ++i) {
            const int bank = std::clamp(state.cylinderBank[i], 0, 1);
            sum[bank] += state.exhaustRunnerPressure[i] + 0.1 * state.exhaustRunnerDynamic[i];
        }
        for (int bank = 0; bank < 2; ++bank) bankRaw_[bank] = scale * sum[bank];
    } else {
        for (int bank = 0; bank < 2; ++bank) {
            const double derivative = (state.exhaustFlow[bank] - previousBankFlow_[bank]) / dt;
            const double k = pi2 * 6800.0 * dt;
            tailpipeRadiation_[bank] += (derivative - tailpipeRadiation_[bank]) * (k / (1 + k));
            bankRaw_[bank] = 0.02 * tailpipeRadiation_[bank];
        }
    }
    for (int bank = 0; bank < 2; ++bank) {
        const double physicalDelay = exhaustSource_ == ExhaustSource::runner
            ? (runnerLength + tailLength) / soundSpeed : 0.0;
        exhaustDelaySamples_[bank] = std::max(1.0, physicalDelay * sampleRate_
                                              + bankDelaySeconds_[bank] * sampleRate_);
    }

    AudioFrames result;
    while ((tick_ + 1) / static_cast<double>(oversampleRate_) <= state.time) {
        ++tick_;
        const double t = (static_cast<double>(tick_) / oversampleRate_ - previousTime_) / dt;
        const double angle = previousAngle_ + t * angleDelta;
        std::array<double, 5> input;
        std::array<double, 4> velocities;
        for (int i = 0; i < gasSources; ++i) {
            input[i] = std::lerp(previousSignal_[i], signals[i], t);
            velocities[i] = std::lerp(previousSpeed_[i], speeds[i], t);
        }
        input[0] = input[1] = 0;
        velocities[0] = velocities[1] = 0;
        input[4] = std::lerp(previousSignal_[4], signals[4], t);
        fir_[writeFir_] = sample(input, velocities, layers);
        for (int bank = 0; bank < 2; ++bank)
            exhaust_[bank].fir[writeFir_] = static_cast<float>(std::lerp(previousBankRaw_[bank], bankRaw_[bank], t));
        if (tick_ % 2 == 0) {
            double left = 0, right = 0;
            int position = writeFir_;
            for (double tap : taps_) {
                left += fir_[position].left * tap;
                right += fir_[position].right * tap;
                if (--position < 0) position = firLength - 1;
            }
            const AudioFrame base{static_cast<float>(left), static_cast<float>(right)};
            std::array<float, 2> bankFiltered{};
            for (int bank = 0; bank < 2; ++bank) {
                double sum = 0;
                int p = writeFir_;
                for (int j = 0; j < firLength; ++j) {
                    sum += exhaust_[bank].fir[p] * taps_[j];
                    if (--p < 0) p = firLength - 1;
                }
                bankFiltered[bank] = static_cast<float>(sum);
            }
            const double dcCoefficient = 1.0 / (1.0 + pi2 * 10.0 / sampleRate_);
            for (int bank = 0; bank < 2; ++bank) {
                auto& channel = exhaust_[bank];
                const double smoothed = channel.inputLowpass.process(bankFiltered[bank]);
                channel.staticDelay[channel.staticWrite] = static_cast<float>(smoothed);
                const double delayed = readRing(channel.staticDelay, channel.staticWrite, exhaustDelaySamples_[bank]);
                channel.staticWrite = (channel.staticWrite + 1) & (outputDelayLength - 1);
                channel.jitterHistory[channel.jitterWrite] = static_cast<float>(delayed);
                channel.jitterWrite = (channel.jitterWrite + 1) % 10;
                channel.seed ^= channel.seed << 13;
                channel.seed ^= channel.seed >> 17;
                channel.seed ^= channel.seed << 5;
                const double jitterUniform = static_cast<double>(channel.seed) / 4294967296.0 * (9.0 * jitterScale);
                const double jitterRaw = channel.jitterNoiseFilter.process(jitterUniform);
                const double jitterDelay = std::clamp(jitterRaw, 0.0, 9.0);
                const int jitterWhole = static_cast<int>(std::floor(jitterDelay));
                const double jitterFraction = jitterDelay - jitterWhole;
                const auto jitterAt = [&](int offset) {
                    int index = (channel.jitterWrite - 1 - offset) % 10;
                    if (index < 0) index += 10;
                    return static_cast<double>(channel.jitterHistory[static_cast<std::size_t>(index)]);
                };
                const double jittered = (1 - jitterFraction) * jitterAt(jitterWhole)
                                      + jitterFraction * jitterAt(jitterWhole + 1);
                channel.dc += (jittered - channel.dc) * dcCoefficient;
                const double filtered = jittered - channel.dc;
                const double derivative = (jittered - channel.previousInput) * sampleRate_;
                channel.previousInput = jittered;
                channel.seed ^= channel.seed << 13;
                channel.seed ^= channel.seed >> 17;
                channel.seed ^= channel.seed << 5;
                const double noiseRandom = static_cast<double>(channel.seed) / 2147483648.0 - 1.0;
                channel.airNoise = channel.airNoiseFilter.process(noiseRandom);
                const double mixed = derivative * 0.01 + filtered * channel.airNoise * (1.0 - 0.01);
                const float conditioned = static_cast<float>(mixed * gain_[0]);
                const float convolved = channel.convolver.process(conditioned);
                channel.spatialDelay[channel.spatialWrite] = convolved;
            }
            const double carrier1 = std::cos(angle), carrier1Sin = std::sin(angle);
            const double carrierHalf = std::cos(0.5 * angle), carrierHalfSin = std::sin(0.5 * angle);
            AudioFrame exhaustFrame{};
            for (int ear = 0; ear < 2; ++ear) {
                double signal = 0;
                for (int bank = 0; bank < 2; ++bank) {
                    const auto& channel = exhaust_[bank];
                    const auto& directPath = exhaustDirect_[ear][bank];
                    const auto& groundPath = exhaustGround_[ear][bank];
                    signal += directPath.gain * readRing(channel.spatialDelay, channel.spatialWrite, directPath.delay);
                    signal += groundPath.gain * readRing(channel.spatialDelay, channel.spatialWrite, groundPath.delay);
                }
                signal = outputLowpass_[ear].process(signal);
                if (ear == 0) exhaustFrame.left = static_cast<float>(signal);
                else exhaustFrame.right = static_cast<float>(signal);
            }
            for (int bank = 0; bank < 2; ++bank)
                exhaust_[bank].spatialWrite = (exhaust_[bank].spatialWrite + 1) & (outputDelayLength - 1);
            const double peak = std::max(std::abs(exhaustFrame.left), std::abs(exhaustFrame.right));
            exhaustLevelPeak_ = std::max(peak, exhaustLevelPeak_ * 0.999);
            if (exhaustLevelPeak_ > 1e-12) {
                const double rawGain = std::clamp(exhaustLevelTarget / exhaustLevelPeak_,
                                                  exhaustMinGain, exhaustMaxGain);
                const double attack = rawGain < exhaustLevelGain_ ? 0.35 : 0.05;
                exhaustLevelGain_ += (rawGain - exhaustLevelGain_) * attack;
            }
            std::array<double, 2> level{exhaustFrame.left * exhaustLevelGain_,
                                        exhaustFrame.right * exhaustLevelGain_};
            // Suppress 0.5 and 1.0 crank-order rumble after the peak leveler.
            // The carriers use the interpolated crank angle, so the baseband
            // low-pass tracks engine speed without coefficient stepping.
            for (int ear = 0; ear < 2; ++ear) {
                level[ear] = exhaustNotch_[ear][0].process(level[ear], carrierHalf, carrierHalfSin);
                level[ear] = exhaustNotch_[ear][1].process(level[ear], carrier1, carrier1Sin);
                level[ear] *= runGate_;
            }
            result.values[result.count++] = {
                static_cast<float>(softLimit(base.left + level[0])),
                static_cast<float>(softLimit(base.right + level[1])),
            };
        }
        writeFir_ = (writeFir_ + 1) % firLength;
    }
    previousTime_ = state.time;
    previousAngle_ = state.angle;
    previousFlow_ = flows;
    previousSignal_ = signals;
    previousSpeed_ = speeds;
    previousBankRaw_ = bankRaw_;
    for (int bank = 0; bank < 2; ++bank) previousBankFlow_[bank] = state.exhaustFlow[bank];
    return result;
}

double tireSquealExcitation(const std::array<double, 4>& slipRatio,
                            const std::array<double, 4>& slipAngle,
                            double speedMps) {
    if (!(speedMps > 1.5) || !std::isfinite(speedMps)) return 0.0;
    double maximum = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        const double ratio = std::isfinite(slipRatio[i]) ? std::abs(slipRatio[i]) : 0.0;
        const double angle = std::isfinite(slipAngle[i]) ? std::abs(slipAngle[i]) : 0.0;
        const double longitudinal = std::max(0.0, ratio - 0.16) / 0.28;
        const double lateral = std::max(0.0, angle - 0.105) / 0.24;
        maximum = std::max(maximum, std::hypot(longitudinal, lateral));
    }
    const double speedFade = std::clamp((speedMps - 1.5) / 8.0, 0.0, 1.0);
    return std::clamp(maximum, 0.0, 1.0) * speedFade;
}

TireAudio::TireAudio(int sampleRate) : sampleRate_(sampleRate) {
    if (sampleRate < 8000 || sampleRate > 192000)
        throw std::invalid_argument("tire audio sample rate out of range");
}

void TireAudio::reset() {
    targetIntensity_ = intensity_ = speed_ = 0.0;
    phaseA_ = phaseB_ = phaseC_ = wobblePhase_ = 0.0;
    noiseLeft_ = 0x9e3779b9u;
    noiseRight_ = 0x85ebca6bu;
}

void TireAudio::excite(double intensity, double speedMps) {
    targetIntensity_ = std::clamp(std::isfinite(intensity) ? intensity : 0.0, 0.0, 1.0);
    speed_ = std::clamp(std::isfinite(speedMps) ? speedMps : 0.0, 0.0, 120.0);
}

AudioFrame TireAudio::sample() {
    const double dt = 1.0 / static_cast<double>(sampleRate_);
    const double smoothing = 1.0 - std::exp(-dt / (targetIntensity_ > intensity_ ? 0.035 : 0.085));
    intensity_ += (targetIntensity_ - intensity_) * smoothing;
    if (intensity_ < 1e-4) return {};
    const double wobble = 0.55 * std::sin(wobblePhase_) + 0.28 * std::sin(wobblePhase_ * 1.73 + 0.7);
    const double base = 760.0 + 520.0 * intensity_ + 55.0 * wobble + 0.35 * speed_;
    wobblePhase_ += 2.0 * pi2 * (21.0 + 17.0 * intensity_) * dt;
    if (wobblePhase_ > pi2) wobblePhase_ -= pi2;
    phaseA_ += pi2 * (base + 42.0 * std::sin(wobblePhase_ * 2.1)) * dt;
    phaseB_ += pi2 * (base * 1.47 + 28.0 * std::sin(wobblePhase_ * 1.31 + 1.2)) * dt;
    phaseC_ += pi2 * (base * 2.03) * dt;
    auto wrapPhase = [](double& p) { if (p > pi2) p -= pi2 * std::floor(p / pi2); };
    wrapPhase(phaseA_); wrapPhase(phaseB_); wrapPhase(phaseC_);
    auto nextNoise = [](std::uint32_t& s) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        return static_cast<double>(s) / 2147483647.5 - 1.0;
    };
    const double tone = 0.50 * std::sin(phaseA_) + 0.27 * std::sin(phaseB_) + 0.13 * std::sin(phaseC_);
    const double am = 0.78 + 0.22 * std::sin(wobblePhase_ * 0.85 + 0.4);
    const double gain = 0.18 * intensity_ * am;
    const double left = std::tanh(gain * (tone + 0.38 * nextNoise(noiseLeft_)));
    const double right = std::tanh(gain * (tone + 0.38 * nextNoise(noiseRight_)));
    return {static_cast<float>(left), static_cast<float>(right)};
}

std::int16_t pcm16(float sample) {
    return static_cast<std::int16_t>(std::lround(32767 * std::clamp(sample, -1.0f, 1.0f)));
}

WavWriter::WavWriter(const std::filesystem::path& path, int rate)
    : out_(path, std::ios::binary), rate_(rate) {
    if (!out_) throw std::runtime_error("cannot open WAV output");
    out_.write("RIFF", 4);
    word(0, 4);
    out_.write("WAVEfmt ", 8);
    word(16, 4);
    word(1, 2);
    word(2, 2);
    word(rate_, 4);
    word(rate_ * 4, 4);
    word(4, 2);
    word(16, 2);
    out_.write("data", 4);
    word(0, 4);
}

WavWriter::~WavWriter() {
    if (out_.is_open()) {
        try { finish(); } catch (...) {}
    }
}

void WavWriter::word(std::uint32_t value, int bytes) {
    for (int i = 0; i < bytes; ++i) out_.put(static_cast<char>((value >> (8 * i)) & 255));
}

void WavWriter::append(AudioFrame frame) {
    if (frames_ >= (std::numeric_limits<std::uint32_t>::max() - 36) / 4)
        throw std::runtime_error("WAV exceeded RIFF size limit");
    word(static_cast<std::uint16_t>(pcm16(frame.left)), 2);
    word(static_cast<std::uint16_t>(pcm16(frame.right)), 2);
    ++frames_;
}

void WavWriter::finish() {
    out_.seekp(4);
    word(frames_ * 4 + 36, 4);
    out_.seekp(40);
    word(frames_ * 4, 4);
    out_.close();
    if (!out_) throw std::runtime_error("cannot finalize WAV output");
}

} // namespace kinetra
