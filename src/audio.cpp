#include "kinetra/audio.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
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
constexpr double airNoiseCutoff = 2000.0;
constexpr double jitterCutoff = 10000.0;
constexpr double jitterScale = 0.6;
constexpr double jetVelocityReference = 50.0;
constexpr double jetStrouhal = 0.2;
constexpr double gateCatchRpm = 750.0;
constexpr double gateStopRpm = 450.0;
constexpr double gateRunHoldSeconds = 0.18;
constexpr double gateFadeInSeconds = 0.28;
constexpr double gateFadeOutSeconds = 0.15;
constexpr double shutdownTailStopRpm = 30.0;
constexpr double shutdownTailFadeOutSeconds = 0.80;

double ambientSoundSpeed() { return std::sqrt(gammaGas * gasR * roomTemperature); }
double exhaustSoundSpeed(double temperature) {
    if (!(std::isfinite(temperature) && temperature > 100.0 && temperature < 3000.0))
        return ambientSoundSpeed();
    return std::sqrt(gammaGas * gasR * temperature);
}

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

AcousticTopology acousticTopology(const EngineConfig& config) {
    AcousticTopology topology;
    topology.twinIntake = config.intakeBranches() == 2;
    topology.inlineEvenFire = inlineEvenFireLayout(config);
    topology.boxerSix = boxerSixLayout(config);
    bool used[2]{};
    for (const int bank : config.banks)
        if (bank >= 0 && bank <= 1) used[bank] = true;
    topology.bankActive = {used[0], used[1]};
    topology.activeBanks = static_cast<int>(used[0]) + static_cast<int>(used[1]);
    if (topology.boxerSix) {
        topology.sourceX = {-0.28, 0.28, topology.twinIntake ? -0.29 : 0.0, 0.29, 0.0};
        topology.bankDelaySeconds = {0.0, 0.0};
        topology.bankGain = {1.0, 1.0};
    } else if (topology.inlineEvenFire) {
        topology.sourceX = {-0.22, 0.22, topology.twinIntake ? -0.29 : 0.0, 0.29, 0.0};
        topology.bankDelaySeconds = {0.0, 0.0};
        topology.bankGain = {1.0, 1.0};
    } else if (topology.activeBanks <= 1) {
        // Single-bank layouts (inline-4) must not radiate from a ghost second bank.
        const double x = used[1] ? 0.0 : 0.0;
        topology.sourceX = {x, x, topology.twinIntake ? -0.29 : 0.0, 0.29, 0.0};
        topology.bankDelaySeconds = {0.0, 0.0};
        topology.bankGain = {1.0, 0.0};
    } else {
        topology.sourceX = {-0.42, 0.42, topology.twinIntake ? -0.29 : 0.0, 0.29, 0.0};
        topology.bankDelaySeconds = {0.0, 0.00045};
        topology.bankGain = {1.0, 0.86};
    }
    return topology;
}

void validateAudioOptions(const AudioOptions& options) {
    const auto finitePositive = [](double value, const char* label) {
        if (!(std::isfinite(value) && value > 0.0 && value <= 1e6))
            throw std::invalid_argument(std::string("invalid audio option: ") + label);
    };
    const auto finiteNonnegative = [](double value, const char* label) {
        if (!(std::isfinite(value) && value >= 0.0 && value <= 1e3))
            throw std::invalid_argument(std::string("invalid audio option: ") + label);
    };
    finitePositive(options.exhaustStaticGain, "exhaustStaticGain");
    finitePositive(options.outletRadiationGain, "outletRadiationGain");
    if (!(std::isfinite(options.exhaustInputCutoffHz) && options.exhaustInputCutoffHz >= 100.0
          && options.exhaustInputCutoffHz <= 10000.0))
        throw std::invalid_argument("invalid audio option: exhaustInputCutoffHz");
    finitePositive(options.exhaustJetNoiseGain, "exhaustJetNoiseGain");
    for (double temperature : {options.waveguideHotTemperature, options.waveguideOutletTemperature}) {
        if (!(std::isfinite(temperature) && temperature >= 250 && temperature <= 1800))
            throw std::invalid_argument("waveguide temperature must be between 250 and 1800 K");
    }
    if (options.exhaustSource == ExhaustSource::waveguide && options.exhaustIr != ExhaustIrMode::dry)
        throw std::invalid_argument("waveguide source requires --exhaust-ir dry");
    finitePositive(options.intakeNoiseGain, "intakeNoiseGain");
    if (!(std::isfinite(options.agcCorrectionWeight)
          && options.agcCorrectionWeight >= 0.0 && options.agcCorrectionWeight <= 1.0))
        throw std::invalid_argument("invalid audio option: agcCorrectionWeight");
    finitePositive(options.agcBaseGain, "agcBaseGain");
    if (!(std::isfinite(options.proceduralMode430GainDb)
          && options.proceduralMode430GainDb >= -24.0 && options.proceduralMode430GainDb <= 12.0))
        throw std::invalid_argument("invalid audio option: proceduralMode430GainDb");
    if (!(std::isfinite(options.proceduralMode430QScale)
          && options.proceduralMode430QScale > 0.1 && options.proceduralMode430QScale <= 4.0))
        throw std::invalid_argument("invalid audio option: proceduralMode430QScale");
    finiteNonnegative(options.mechanicalLayerGain, "mechanicalLayerGain");
    finiteNonnegative(options.intakeLayerGain, "intakeLayerGain");
    finiteNonnegative(options.turbulenceLayerGain, "turbulenceLayerGain");
    finiteNonnegative(options.valveSeatGain, "valveSeatGain");
    if (!(std::isfinite(options.exhaustAttackGain)
          && options.exhaustAttackGain >= 0.0 && options.exhaustAttackGain <= 64.0))
        throw std::invalid_argument("invalid audio option: exhaustAttackGain");
}

AudioOptions audioCandidateOptions() {
    AudioOptions options;
    options.startupGate = StartupGateMode::stateMachine;
    options.propagation = PropagationMode::pathResolved;
    // Explicitly legacy-anchored: AGC mastering, runner source, procedural
    // modal IR, legacy flow noise, both order notches, no directivity and no
    // coupled rate-hardening change at 48 kHz.
    options.mastering = MasteringMode::legacy;
    options.flowNoise = FlowNoiseMode::legacy;
    options.exhaustSource = ExhaustSource::runner;
    options.exhaustIr = ExhaustIrMode::procedural;
    options.notchHalfOrder = options.notchFirstOrder = true;
    options.exhaustDirectivity = false;
    options.loadDependentMix = false;
    options.rateHardening = false;
    return options;
}

AudioOptions audioDefaultOptions() {
    return audioCandidateOptions();
}

AudioOptions audioCandidateFullOptions() {
    AudioOptions options;
    options.mastering = MasteringMode::fixedGain;
    options.startupGate = StartupGateMode::stateMachine;
    options.propagation = PropagationMode::pathResolved;
    options.flowNoise = FlowNoiseMode::stateDriven;
    options.exhaustSource = ExhaustSource::outletRadiation;
    options.exhaustIr = ExhaustIrMode::dry;
    options.exhaustDirectivity = true;
    options.outletRadiationGain = candidateOutletRadiationGain;
    options.loadDependentMix = true;
    options.rateHardening = true;
    return options;
}

AudioOptions audioCandidateResonanceOptions() {
    AudioOptions options = audioDefaultOptions();
    options.proceduralMode430GainDb = candidateResonanceMode430GainDb;
    options.proceduralMode430QScale = candidateResonanceMode430QScale;
    return options;
}

AudioOptions audioCandidateAttackOptions() {
    AudioOptions options = audioDefaultOptions();
    options.exhaustAttackGain = candidateAttackGain;
    return options;
}

AudioOptions audioCandidateDynamicsOptions() {
    AudioOptions options = audioDefaultOptions();
    options.agcCorrectionWeight = candidateDynamicsAgcWeight;
    options.agcLimiterStabilize = true;
    return options;
}

AudioOptions audioCandidateResonanceGentleOptions() {
    AudioOptions options = audioDefaultOptions();
    options.proceduralMode430GainDb = candidateResonanceGentleMode430GainDb;
    options.proceduralMode430QScale = candidateResonanceGentleMode430QScale;
    return options;
}

AudioOptions audioCandidateAttackGentleOptions() {
    AudioOptions options = audioDefaultOptions();
    options.exhaustAttackGain = candidateAttackGentleGain;
    return options;
}

AudioOptions audioCandidateDynamicsGentleOptions() {
    AudioOptions options = audioDefaultOptions();
    options.agcCorrectionWeight = candidateDynamicsGentleAgcWeight;
    options.agcLimiterStabilize = true;
    return options;
}

AudioOptions audioCandidateSpectralOptions() {
    AudioOptions options = audioCandidateResonanceGentleOptions();
    options.exhaustAttackGain = candidateAttackGentleGain;
    // Legacy dynamics stay untouched: weight 1.0 (default), stabilization off.
    options.agcCorrectionWeight = 1.0;
    options.agcLimiterStabilize = false;
    return options;
}

bool parseMasteringMode(std::string_view text, MasteringMode& mode) {
    if (text == "legacy") { mode = MasteringMode::legacy; return true; }
    if (text == "fixed" || text == "fixed-gain") { mode = MasteringMode::fixedGain; return true; }
    if (text == "raw") { mode = MasteringMode::raw; return true; }
    return false;
}
bool parseStartupGateMode(std::string_view text, StartupGateMode& mode) {
    if (text == "legacy") { mode = StartupGateMode::legacy; return true; }
    if (text == "state" || text == "state-machine") { mode = StartupGateMode::stateMachine; return true; }
    return false;
}
bool parsePropagationMode(std::string_view text, PropagationMode& mode) {
    if (text == "legacy") { mode = PropagationMode::legacy; return true; }
    if (text == "path" || text == "path-resolved" || text == "temperature") {
        mode = PropagationMode::pathResolved; return true;
    }
    return false;
}
bool parseFlowNoiseMode(std::string_view text, FlowNoiseMode& mode) {
    if (text == "legacy") { mode = FlowNoiseMode::legacy; return true; }
    if (text == "state" || text == "state-driven") { mode = FlowNoiseMode::stateDriven; return true; }
    return false;
}
bool parseExhaustSource(std::string_view text, ExhaustSource& source) {
    if (text == "runner") { source = ExhaustSource::runner; return true; }
    if (text == "tailpipe") { source = ExhaustSource::tailpipe; return true; }
    if (text == "volume-monopole") { source = ExhaustSource::volumeMonopole; return true; }
    if (text == "waveguide") { source = ExhaustSource::waveguide; return true; }
    if (text == "outlet-radiation" || text == "outlet" || text == "radiation") {
        source = ExhaustSource::outletRadiation; return true;
    }
    return false;
}
bool parseExhaustIrMode(std::string_view text, ExhaustIrMode& mode) {
    if (text == "procedural" || text == "modal") { mode = ExhaustIrMode::procedural; return true; }
    if (text == "dry" || text == "none" || text == "bypass") { mode = ExhaustIrMode::dry; return true; }
    return false;
}
std::string_view audioModeName(MasteringMode mode) {
    switch (mode) {
        case MasteringMode::legacy: return "legacy";
        case MasteringMode::fixedGain: return "fixed";
        case MasteringMode::raw: return "raw";
    }
    return "legacy";
}
std::string_view audioModeName(StartupGateMode mode) {
    return mode == StartupGateMode::legacy ? "legacy" : "state";
}
std::string_view audioModeName(PropagationMode mode) {
    return mode == PropagationMode::legacy ? "legacy" : "path";
}
std::string_view audioModeName(FlowNoiseMode mode) {
    return mode == FlowNoiseMode::legacy ? "legacy" : "state";
}
std::string_view audioModeName(ExhaustSource source) {
    switch (source) {
        case ExhaustSource::runner: return "runner";
        case ExhaustSource::tailpipe: return "tailpipe";
        case ExhaustSource::outletRadiation: return "outlet-radiation";
        case ExhaustSource::volumeMonopole: return "volume-monopole";
        case ExhaustSource::waveguide: return "waveguide";
    }
    return "runner";
}
std::string_view audioModeName(ExhaustIrMode mode) {
    return mode == ExhaustIrMode::procedural ? "procedural" : "dry";
}
std::string_view audioModeName(StartupGateState state) {
    switch (state) {
        case StartupGateState::off: return "off";
        case StartupGateState::cranking: return "cranking";
        case StartupGateState::running: return "running";
        case StartupGateState::stopped: return "stopped";
    }
    return "off";
}

double radiationDirectivity(double cosTheta, double mach) {
    const double cosAngle = std::clamp(cosTheta, -1.0, 1.0);
    const double m = std::clamp(mach, 0.0, 0.8);
    const double aperture = 0.5 * (1.0 + cosAngle);
    const double convective = 1.0 - m * cosAngle;
    return aperture / (convective * convective);
}

Acoustics::Acoustics(int sampleRate, double listenerDistance, double listenerOffset, bool twinIntake,
                     bool inlineEvenFire, bool boxerSix, const AudioOptions& options) {
    initialize(sampleRate, listenerDistance, listenerOffset, twinIntake, inlineEvenFire, boxerSix,
               options, nullptr);
}

Acoustics::Acoustics(const EngineConfig& config, int sampleRate, double listenerDistance,
                     double listenerOffset, const AudioOptions& options) {
    acousticConfig_ = config;
    const auto topology = acousticTopology(config);
    initialize(sampleRate, listenerDistance, listenerOffset, topology.twinIntake,
               topology.inlineEvenFire, topology.boxerSix, options, &topology);
}

void Acoustics::initialize(int sampleRate, double listenerDistance, double listenerOffset, bool twinIntake,
                           bool inlineEvenFire, bool boxerSix, const AudioOptions& options,
                           const AcousticTopology* topology) {
    sampleRate_ = sampleRate;
    oversampleRate_ = 2 * sampleRate;
    twinIntake_ = twinIntake;
    listenerDistance_ = listenerDistance;
    listenerOffset_ = listenerOffset;
    inlineEvenFire_ = inlineEvenFire;
    boxerSix_ = boxerSix;
    if (topology) {
        configTopology_ = *topology;
        configTopologyValid_ = true;
    }
    if (sampleRate != 48000 && sampleRate != 96000) throw std::invalid_argument("audio supports 48 or 96 kHz");
    if (!(listenerDistance > 0.3 && listenerDistance < 5.2 && std::abs(listenerOffset) < 2))
        throw std::invalid_argument("listener outside supported position");
    validateAudioOptions(options);
    options_ = options;
    exhaustSource_ = options_.exhaustSource;
    waveguide_.reset();
    if (exhaustSource_ == ExhaustSource::waveguide) {
        if (!acousticConfig_) throw std::invalid_argument("waveguide requires engine geometry");
        waveguide_ = std::make_unique<ExhaustWaveguide>(*acousticConfig_, oversampleRate_,
            options_.waveguideHotTemperature, options_.waveguideOutletTemperature);
    }
    if (topology) {
        topology_ = *topology;
    } else {
        topology_ = {};
        topology_.twinIntake = twinIntake;
        topology_.inlineEvenFire = inlineEvenFire;
        topology_.boxerSix = boxerSix;
        topology_.activeBanks = 2;
        topology_.bankActive = {true, true};
        if (inlineEvenFire || boxerSix) {
            // A V8-style asymmetric bank delay/gain turns interleaved six-cylinder
            // exhaust pulses into a 3-cylinder half-order warble. Keep both groups
            // equal and close together so they merge into a smooth 3rd-order tone.
            topology_.bankDelaySeconds = {0.0, 0.0};
            topology_.bankGain = {1.0, 1.0};
        } else {
            topology_.bankDelaySeconds = {0.0, 0.00045};
            topology_.bankGain = {1.0, 0.86};
        }
        topology_.sourceX = boxerSix
            ? std::array{-0.28, 0.28, twinIntake ? -0.29 : 0.0, 0.29, 0.0}
            : inlineEvenFire
            ? std::array{-0.22, 0.22, twinIntake ? -0.29 : 0.0, 0.29, 0.0}
            : std::array{-0.42, 0.42, twinIntake ? -0.29 : 0.0, 0.29, 0.0};
    }
    const bool pathResolved = options_.propagation == PropagationMode::pathResolved;
    if (pathResolved) {
        bankDelaySeconds_ = topology_.bankDelaySeconds;
        bankGain_ = topology_.bankGain;
        for (int bank = 0; bank < 2; ++bank)
            if (!topology_.bankActive[bank]) bankGain_[bank] = 0.0;
    } else if (inlineEvenFire || boxerSix) {
        bankDelaySeconds_ = {0.0, 0.0};
        bankGain_ = {1.0, 1.0};
    } else {
        bankDelaySeconds_ = {0.0, 0.00045};
        bankGain_ = {1.0, 0.86};
    }
    const std::array sourceX = pathResolved
        ? topology_.sourceX
        : boxerSix
        ? std::array{-0.28, 0.28, twinIntake ? -0.29 : 0.0, 0.29, 0.0}
        : inlineEvenFire
        ? std::array{-0.22, 0.22, twinIntake ? -0.29 : 0.0, 0.29, 0.0}
        : std::array{-0.42, 0.42, twinIntake ? -0.29 : 0.0, 0.29, 0.0};
    const std::array sourceHeight = topology_.sourceHeight;
    const double propagationSpeed = pathResolved ? ambientSoundSpeed() : soundSpeed;
    for (int ear = 0; ear < 2; ++ear) {
        const double earX = listenerOffset + (ear == 0 ? -0.0875 : 0.0875);
        for (int source = 0; source < 5; ++source) {
            const double distance = std::hypot(listenerDistance, earX - sourceX[source]);
            const double d = std::hypot(distance, 1.18 - sourceHeight[source]);
            const double reflected = std::hypot(distance, 1.18 + sourceHeight[source]);
            direct_[ear][source] = {d / propagationSpeed * oversampleRate_, airDensity / (4 * pi * d)};
            ground_[ear][source] = {reflected / propagationSpeed * oversampleRate_, 0.23 * airDensity / (4 * pi * reflected)};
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
            if (pathResolved && !topology_.bankActive[bank]) {
                exhaustDirect_[ear][bank] = {1.0, 0.0};
                exhaustGround_[ear][bank] = {1.0, 0.0};
            }
            const double earX = listenerOffset + (ear == 0 ? -0.0875 : 0.0875);
            const double dx = listenerDistance;
            const double dy = earX - sourceX[bank];
            const double dz = 1.18 - sourceHeight[bank];
            exhaustCosTheta_[ear][bank] = dx / std::sqrt(dx * dx + dy * dy + dz * dz);
            exhaustDirectivity_[ear][bank] = 1.0;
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
        // The direct-form structural resonator peak gain scales as
        // 1/sin(2*pi*f/oversampleRate); normalize rate-hardened chains so the
        // mechanical layer has the same physical gain at 48 and 96 kHz.
        modeScale_[i] = options_.rateHardening
            ? std::sin(pi2 * frequency / oversampleRate_)
              / std::sin(pi2 * frequency / 96000.0)
            : 1.0;
    }
    seatDecayFactor_ = options_.rateHardening
        ? std::exp(std::log(0.32) * 96000.0 / oversampleRate_)
        : 0.32;
    double sum = 0;
    // Explicit rate hardening keeps a fixed physical decimator bandwidth
    // (19.68 kHz at 48 and 96 kHz) so the 96 kHz render is not wider-band than
    // the 48 kHz render. The legacy/default chain preserves its 0.205 *
    // oversample-rate cutoff.
    const double cutoff = options_.rateHardening
        ? (0.205 * 96000.0) / oversampleRate_ : 0.205;
    for (int i = 0; i < firLength; ++i) {
        const double center = i - (firLength - 1) / 2.0;
        const double taper = 0.42 - 0.5 * std::cos(pi2 * i / (firLength - 1))
                                + 0.08 * std::cos(2 * pi2 * i / (firLength - 1));
        taps_[i] = 2 * cutoff * sinc(2 * cutoff * center) * taper;
        sum += taps_[i];
    }
    for (auto& tap : taps_) tap /= sum;
    for (int ear = 0; ear < 2; ++ear) {
        const double outputCutoff = options_.rateHardening ? 18000.0 : 0.45 * sampleRate_;
        outputLowpass_[ear].setCutoff(outputCutoff, sampleRate_);
        for (auto& notch : exhaustNotch_[ear]) notch.setBandwidth(2.0, sampleRate_);
    }
    exhaust_[0].seed = 0x1f123bb5u;
    exhaust_[1].seed = 0x6a09e667u;
    // Waveguide-only overrun detail control: during low-load deceleration
    // through ~2000-2500 RPM the passive pipe network leaves excess 1-4 kHz
    // detail exposed as the low-frequency exhaust pulses weaken. Smoothly
    // trim only that high band while the engine is decelerating under closed
    // throttle; acceleration, high RPM, steady idle/cruise and every
    // non-waveguide source remain bit-identically untouched.
    waveguideLowCoefficient_ = 1.0 - std::exp(-pi2 * 350.0 / sampleRate_);
    waveguideHfSmooth_ = 1.0 - std::exp(-1.0 / (sampleRate_ * 0.12));
    waveguideHfTarget_ = 1.0;
    previousRpm_ = 0.0;
    for (auto& channel : exhaust_) {
        channel.waveguideLowpass = 0.0;
        channel.waveguideHfGain = 1.0;
        channel.waveguideHfInitialized = false;
        const double sourceCutoff = waveguide_ ? std::min(options_.exhaustInputCutoffHz,
            0.85 * waveguide_->planarLimitHz()) : options_.exhaustInputCutoffHz;
        channel.inputLowpass.setCutoff(sourceCutoff, sampleRate_);
        channel.jitterNoiseFilter.setCutoff(jitterCutoff, sampleRate_);
        channel.airNoiseFilter.setCutoff(airNoiseCutoff, sampleRate_);
    }
    // Firing-event attack detail filter: deterministic 1-4 kHz band-pass for
    // short combustion/valve noise bursts, specified in physical Hz/Q so 48 and
    // 96 kHz renders share the same analog response.
    constexpr double attackCenterHz = 1450.0;
    constexpr double attackQ = 0.90;
    const auto setBandPass = [this](AttackFilter& filter, double centerHz, double quality) {
        const double omega = pi2 * centerHz / sampleRate_;
        const double alpha = std::sin(omega) / (2.0 * quality);
        const double a0 = 1.0 + alpha;
        filter.b0 = alpha / a0;
        filter.b1 = 0.0;
        filter.b2 = -alpha / a0;
        filter.a1 = -2.0 * std::cos(omega) / a0;
        filter.a2 = (1.0 - alpha) / a0;
    };
    setBandPass(attackFilter_, attackCenterHz, attackQ);
    // Broad 1-4 kHz detector used to schedule the attack detail relative to
    // the existing exhaust presence band (keeps the relative boost consistent
    // across engines and operating points rather than fixed to total loudness).
    setBandPass(attackDetector_, 2000.0, 0.5);
    attackChannels_ = {};
    for (auto& filter : attackLowpass_) filter.setCutoff(2600.0, sampleRate_);
    attackSpatialDelay_ = {};
    attackReference_.fill(0.0);
    attackDetectorX1_.fill(0.0); attackDetectorX2_.fill(0.0);
    attackDetectorY1_.fill(0.0); attackDetectorY2_.fill(0.0);
    attackSpatialReferenceGain_ = std::max(
        1e-6, exhaustDirect_[0][0].gain + exhaustGround_[0][0].gain);
    attackSpatialWrite_ = 0;
    previousBurning_.fill(false);
    attackAngleValid_ = false;
    limiterActivity_ = 0.0;
    effectiveAgcWeight_ = options_.agcCorrectionWeight;
    buildProceduralImpulseResponse();
}

void Acoustics::configure(const AudioOptions& options) {
    if (tick_ != 0 || previousTime_ != 0.0)
        throw std::logic_error("audio options must be configured before the first update");
    validateAudioOptions(options);
    initialize(sampleRate_, listenerDistance_, listenerOffset_, twinIntake_, inlineEvenFire_, boxerSix_,
               options, configTopologyValid_ ? &configTopology_ : nullptr);
}

void Acoustics::setExhaustSource(ExhaustSource source) {
    if (source != exhaustSource_ &&
        (source == ExhaustSource::waveguide || exhaustSource_ == ExhaustSource::waveguide))
        throw std::logic_error("waveguide source must be selected when constructing Acoustics");
    options_.exhaustSource = source;
    exhaustSource_ = source;
}

AudioDiagnostics Acoustics::diagnostics() const {
    AudioDiagnostics result;
    result.rawExhaustPeak = diagRawPeak_;
    result.masteredExhaustPeak = diagMasteredPeak_;
    result.outputPeak = diagOutputPeak_;
    if (diagFrames_ > 0) {
        result.rawExhaustRms = std::sqrt(diagRawSquares_ / diagFrames_);
        result.masteredExhaustRms = std::sqrt(diagMasteredSquares_ / diagFrames_);
        result.outputRms = std::sqrt(diagOutputSquares_ / diagFrames_);
    }
    result.appliedGain = options_.mastering == MasteringMode::legacy
        ? (options_.agcCorrectionWeight == 1.0 ? exhaustLevelGain_ : effectiveGain_)
        : options_.exhaustStaticGain;
    result.minAppliedGain = diagMinGain_ > 0.0 ? diagMinGain_ : result.appliedGain;
    result.maxAppliedGain = diagMaxGain_ > 0.0 ? diagMaxGain_ : result.appliedGain;
    result.gateGain = options_.startupGate == StartupGateMode::legacy ? runGate_ : candidateGate_;
    result.gateState = gateState_;
    result.activeBanks = topology_.activeBanks;
    result.bankActive = topology_.bankActive;
    result.travelTimeSeconds = travelTimeSeconds_;
    result.layerGain = gain_;
    result.outputFrames = diagFrames_;
    result.finite = diagFinite_;
    result.attackRms = diagFrames_ > 0 ? std::sqrt(diagAttackSquares_ / diagFrames_) : 0.0;
    result.attackEvents = diagAttackEvents_;
    result.effectiveAgcWeight = effectiveAgcWeight_;
    result.waveguidePlanarLimitHz = waveguide_ ? waveguide_->planarLimitHz() : 0;
    result.effectiveExhaustInputHz = waveguide_ ? std::min(options_.exhaustInputCutoffHz,
        0.85 * result.waveguidePlanarLimitHz) : options_.exhaustInputCutoffHz;
    return result;
}

void Acoustics::resetDiagnostics() {
    diagRawPeak_ = diagMasteredPeak_ = diagOutputPeak_ = 0.0;
    diagRawSquares_ = diagMasteredSquares_ = diagOutputSquares_ = 0.0;
    diagAttackSquares_ = 0.0;
    diagMinGain_ = diagMaxGain_ = 0.0;
    diagAttackEvents_ = 0;
    diagFrames_ = 0;
    diagFinite_ = true;
}

void Acoustics::resetStartupGate() {
    runGate_ = 0.0;
    runHold_ = 0.0;
    runLatched_ = false;
    firstUpdate_ = true;
    gateState_ = StartupGateState::off;
    gateTarget_ = 0.0;
    candidateGate_ = 0.0;
    shutdownTailActive_ = false;
}

std::unique_ptr<Acoustics> makeAcoustics(const EngineConfig& config, const AcousticsSetup& setup) {
    validateAudioOptions(setup.options);
    if (!setup.impulseResponse.empty() && setup.options.exhaustIr == ExhaustIrMode::dry)
        throw std::invalid_argument("cannot combine an external impulse response with dry exhaust filtering");
    auto acoustics = std::make_unique<Acoustics>(config, setup.rate, setup.listenerDistance,
                                                 setup.listenerOffset, setup.options);
    if (!setup.impulseResponse.empty()) acoustics->loadImpulseResponse(setup.impulseResponse);
    return acoustics;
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
    const double mode430Gain = std::pow(10.0, options_.proceduralMode430GainDb / 20.0);
    for (std::size_t i = 0; i < length; ++i) {
        const double t = static_cast<double>(i) / sampleRate_;
        double value = 0;
        for (const auto& mode : modes) {
            const bool target = mode.frequency == 430.0;
            const double amplitude = target ? mode.amplitude * mode430Gain : mode.amplitude;
            const double decay = target ? mode.decay * options_.proceduralMode430QScale : mode.decay;
            value += amplitude * std::exp(-t / decay)
                   * std::sin(pi2 * mode.frequency * t + mode.phase);
        }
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

double Acoustics::gridNoise(int slot, std::uint32_t seed, double time) {
    // Rate-independent deterministic noise on a fixed 48 kHz grid, linearly
    // interpolated to the local processing rate. This makes 48 and 96 kHz
    // candidate renders share the same underlying stochastic waveform.
    const double position = time * 48000.0;
    const std::uint64_t index = static_cast<std::uint64_t>(std::floor(std::max(0.0, position)));
    const double fraction = std::max(0.0, position) - static_cast<double>(index);
    const auto hash = [&](std::uint64_t value) {
        std::uint64_t x = value + (static_cast<std::uint64_t>(seed) << 32) + 0x9e3779b97f4a7c15ull;
        x ^= x >> 30; x *= 0xbf58476d1ce4e5b9ull;
        x ^= x >> 27; x *= 0x94d049bb133111ebull;
        x ^= x >> 31;
        return static_cast<double>(static_cast<std::uint32_t>(x >> 32)) / 2147483648.0 - 1.0;
    };
    if (!gridNoiseInit_[static_cast<std::size_t>(slot)] || index != gridNoiseIndex_[static_cast<std::size_t>(slot)]) {
        if (gridNoiseInit_[static_cast<std::size_t>(slot)]
            && index == gridNoiseIndex_[static_cast<std::size_t>(slot)] + 1) {
            gridNoisePrev_[static_cast<std::size_t>(slot)] = gridNoiseNext_[static_cast<std::size_t>(slot)];
        } else {
            gridNoisePrev_[static_cast<std::size_t>(slot)] = hash(index);
        }
        gridNoiseNext_[static_cast<std::size_t>(slot)] = hash(index + 1);
        gridNoiseIndex_[static_cast<std::size_t>(slot)] = index;
        gridNoiseInit_[static_cast<std::size_t>(slot)] = true;
    }
    const auto s = static_cast<std::size_t>(slot);
    return (1.0 - fraction) * gridNoisePrev_[s] + fraction * gridNoiseNext_[s];
}

AudioFrame Acoustics::sample(const std::array<double, 5>& values, const std::array<double, 4>& speed, AudioMix layers,
                             double time) {
    const bool stateNoise = options_.flowNoise == FlowNoiseMode::stateDriven;
    const std::array target{
        layers.exhaust ? 1.0 : 0.0,
        (layers.intake ? 1.0 : 0.0) * mixScale_[1],
        (layers.mechanical ? 1.0 : 0.0) * mixScale_[2],
        (layers.turbulence ? 1.0 : 0.0) * mixScale_[3]};
    for (int i = 0; i < 4; ++i) gain_[i] += (target[i] - gain_[i]) * (75.0 / oversampleRate_);
    const int intakeSources = twinIntake_ ? 2 : 1;
    for (int s = 0; s < intakeSources; ++s) {
        const int i = 2 + s;
        double excitation = 0.0;
        if (stateNoise) {
            static constexpr std::array<std::uint32_t, 2> seeds{0xc2b2ae35u, 0x27d4eb2fu};
            excitation = gridNoise(i, seeds[static_cast<std::size_t>(s)], time);
        } else {
            noiseSeed_ ^= noiseSeed_ << 13;
            noiseSeed_ ^= noiseSeed_ >> 17;
            noiseSeed_ ^= noiseSeed_ << 5;
            excitation = static_cast<double>(noiseSeed_) / 2147483648.0 - 1.0;
        }
        const double velocity = std::abs(speed[i]);
        const double cutoff = std::min(5500.0, 120 + 21 * velocity);
        const double weight = (pi2 * cutoff) / (oversampleRate_ + pi2 * cutoff);
        turbulence_[i] += (excitation - turbulence_[i]) * weight;
        const double strength = (stateNoise ? options_.intakeNoiseGain : 0.0025) * velocity * velocity;
        delays_[i][writeDelay_] = static_cast<float>(
            values[i] * gain_[1] * options_.intakeLayerGain
            + gain_[3] * strength * turbulence_[i] * options_.turbulenceLayerGain);
    }
    double structural = 0;
    for (std::size_t i = 0; i < modes_.size(); ++i)
        structural += modes_[i].update(values[4] + seatImpulse_) * modeScale_[i];
    seatImpulse_ *= seatDecayFactor_;
    delays_[4][writeDelay_] = static_cast<float>(
        structural * gain_[2] * options_.mechanicalLayerGain);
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

void Acoustics::updateStartupGate(const EngineState& state, double dt, double rpmNow) {
    const bool flags = state.engineFlagsValid;
    const bool ignitionOff = flags && !state.ignitionOn;
    const bool starter = flags && state.starterActive;
    const bool runningSignal = flags ? state.running : (rpmNow > gateCatchRpm);
    const bool starting = starter || (!flags && rpmNow > 0.0 && rpmNow <= gateCatchRpm);
    if (firstUpdate_) {
        firstUpdate_ = false;
        runHold_ = 0.0;
        runLatched_ = false;
        if (ignitionOff && rpmNow < 30.0) {
            gateState_ = StartupGateState::off;
            candidateGate_ = gateTarget_ = 0.0;
        } else if (starting) {
            gateState_ = StartupGateState::cranking;
            candidateGate_ = gateTarget_ = 0.0;
        } else if (rpmNow > gateCatchRpm && runningSignal) {
            gateState_ = StartupGateState::running;
            candidateGate_ = gateTarget_ = 1.0;
            runLatched_ = true;
        } else {
            gateState_ = StartupGateState::off;
            candidateGate_ = gateTarget_ = 0.0;
        }
        return;
    }
    const double stopRpm = options_.shutdownTail ? shutdownTailStopRpm : gateStopRpm;
    if (ignitionOff) {
        if (gateState_ == StartupGateState::running && rpmNow >= stopRpm) {
            // Ignition cut while the engine is still turning: keep the pumping
            // exhaust audible through the run-down instead of muting at once.
            gateTarget_ = 1.0;
        } else {
            if (gateState_ == StartupGateState::running && options_.shutdownTail)
                shutdownTailActive_ = true;
            if (gateState_ != StartupGateState::off) gateState_ = StartupGateState::stopped;
            gateTarget_ = 0.0;
            runHold_ = 0.0;
            runLatched_ = false;
            if (gateState_ == StartupGateState::stopped && candidateGate_ <= 1e-6) {
                gateState_ = StartupGateState::off;
                shutdownTailActive_ = false;
            }
        }
    } else if (gateState_ == StartupGateState::off) {
        if (starting) {
            gateState_ = StartupGateState::cranking;
            gateTarget_ = 0.0;
            shutdownTailActive_ = false;
        } else if (rpmNow > gateCatchRpm && runningSignal) {
            runHold_ += dt;
            if (runHold_ >= gateRunHoldSeconds) {
                gateState_ = StartupGateState::running;
                runLatched_ = true;
                gateTarget_ = 1.0;
                shutdownTailActive_ = false;
            }
        } else {
            runHold_ = 0.0;
            gateTarget_ = 0.0;
        }
    } else if (gateState_ == StartupGateState::cranking) {
        if (starting) {
            gateTarget_ = 0.0;
            runHold_ = 0.0;
        } else if (rpmNow > gateCatchRpm && runningSignal) {
            runHold_ += dt;
            if (runHold_ >= gateRunHoldSeconds) {
                gateState_ = StartupGateState::running;
                runLatched_ = true;
                gateTarget_ = 1.0;
                shutdownTailActive_ = false;
            }
        } else if (rpmNow < stopRpm) {
            gateState_ = StartupGateState::stopped;
            gateTarget_ = 0.0;
            runHold_ = 0.0;
        } else {
            gateTarget_ = 0.0;
        }
    } else if (gateState_ == StartupGateState::running) {
        if (rpmNow < stopRpm || (!runningSignal && !options_.shutdownTail) || starter) {
            if (options_.shutdownTail && !starter) shutdownTailActive_ = true;
            gateState_ = StartupGateState::stopped;
            gateTarget_ = 0.0;
            runLatched_ = false;
        } else {
            gateTarget_ = 1.0;
        }
    } else { // stopped
        if (starting) {
            gateState_ = StartupGateState::cranking;
            gateTarget_ = 0.0;
            runHold_ = 0.0;
            shutdownTailActive_ = false;
        } else if (rpmNow > gateCatchRpm && runningSignal && !ignitionOff) {
            runHold_ += dt;
            if (runHold_ >= gateRunHoldSeconds) {
                gateState_ = StartupGateState::running;
                runLatched_ = true;
                gateTarget_ = 1.0;
                shutdownTailActive_ = false;
            }
        } else {
            gateTarget_ = 0.0;
        }
        if (gateState_ == StartupGateState::stopped && candidateGate_ <= 1e-6
            && (ignitionOff || rpmNow < stopRpm)) {
            gateState_ = StartupGateState::off;
            shutdownTailActive_ = false;
        }
    }
}

AudioFrames Acoustics::update(const EngineState& state, AudioMix layers, AudioStemFrames* stems) {
    const double dt = state.time - previousTime_;
    if (!(dt > 0 && dt < 1.01 / 30000))
        throw std::invalid_argument("audio requires monotonic, CFL-resolution source timestamps");
    double angleDelta = state.angle - previousAngle_;
    if (angleDelta < -0.5 * cycle) angleDelta += cycle;
    if (angleDelta > 0.5 * cycle) angleDelta -= cycle;
    const bool legacyMastering = options_.mastering == MasteringMode::legacy;
    const bool rawMastering = options_.mastering == MasteringMode::raw;
    const bool stateNoise = options_.flowNoise == FlowNoiseMode::stateDriven;
    const bool pathResolved = options_.propagation == PropagationMode::pathResolved;
    const bool stateGate = options_.startupGate == StartupGateMode::stateMachine;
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
    if (state.valveSeatVelocity > 0)
        seatImpulse_ += 8 * state.valveSeatVelocity * options_.valveSeatGain;

    // Do not let the exhaust leveler broadcast starter cranking / low-RPM
    // pumping chatter. Wait until the engine has caught, then fade the
    // running exhaust in smoothly. If the first state is already running
    // (steady-state tests or warm sessions), open immediately.
    const double rpmNow = std::abs(state.rpm());
    if (exhaustSource_ == ExhaustSource::waveguide) {
        const double rpmRate = previousRpm_ > 0.0 ? (rpmNow - previousRpm_) / std::max(dt, 1e-9) : 0.0;
        const double decel = std::clamp((-rpmRate - 150.0) / 450.0, 0.0, 1.0);
        const double rpmLow = std::clamp((2500.0 - rpmNow) / 500.0, 0.0, 1.0);
        const double load = std::clamp(std::max(state.pedal, state.throttle), 0.0, 1.0);
        const double closedThrottle = std::clamp((0.25 - load) / 0.25, 0.0, 1.0);
        const double trim = decel * rpmLow * closedThrottle;
        waveguideHfTarget_ = 1.0 - trim * 0.92;
    } else {
        waveguideHfTarget_ = 1.0;
    }
    previousRpm_ = rpmNow;
    if (!stateGate) {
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
    } else {
        updateStartupGate(state, dt, rpmNow);
    }

    // Phase A dynamics candidate: blend the weighted AGC correction toward
    // the legacy full-correction path while the engine limiter is active so
    // limiter cycling stays bounded. Neutral unless explicitly enabled.
    double effectiveWeight = options_.agcCorrectionWeight;
    if (legacyMastering && options_.agcLimiterStabilize) {
        const double target = state.limiter ? 1.0 : 0.0;
        const double smoothing = 1.0 - std::exp(-dt / 0.25);
        limiterActivity_ += (target - limiterActivity_) * smoothing;
        effectiveWeight = std::clamp(
            options_.agcCorrectionWeight
                + (1.0 - options_.agcCorrectionWeight) * limiterActivity_,
            0.0, 1.0);
    }
    effectiveAgcWeight_ = effectiveWeight;

    // State-driven load mix: intake/mechanical layers follow pedal/throttle
    // demand in the candidate; turbulence/exhaust are flow-driven already.
    // The independent intake/mechanical flags expose the same curves for
    // listening experiments with the conservative legacy-noise chain.
    const bool coupledLoadMix = stateNoise && options_.loadDependentMix;
    if (coupledLoadMix || options_.loadDependentIntakeMix || options_.loadDependentMechanicalMix) {
        const double load = std::clamp(std::max(state.pedal, state.throttle), 0.0, 1.0);
        const double intakeScale = (coupledLoadMix || options_.loadDependentIntakeMix)
            ? 0.35 + 0.65 * load : 1.0;
        const double mechanicalScale = (coupledLoadMix || options_.loadDependentMechanicalMix)
            ? 0.75 + 0.25 * load : 1.0;
        mixScale_ = {1.0, intakeScale, mechanicalScale, 1.0};
    } else {
        mixScale_ = {1.0, 1.0, 1.0, 1.0};
    }

    // State quantities used by temperature/path propagation, outlet radiation,
    // flow noise and directivity. All are read-only views of the CFD state.
    const double exhaustTemperature = state.exhaustTemperature > 1.0 ? state.exhaustTemperature : roomTemperature;
    const double hotSoundSpeed = exhaustSoundSpeed(exhaustTemperature);
    double pressureRatio = state.exhaustPressure > 1.0 ? state.exhaustPressure / atmosphere : 1.0;
    pressureRatio = std::clamp(pressureRatio, 0.2, 5.0);
    const double temperatureRatio = std::clamp(roomTemperature / exhaustTemperature, 0.2, 5.0);
    const double outletDensityRatio = pressureRatio * temperatureRatio;
    const double outletRadius = state.exhaustOutletRadius > 1e-4 ? state.exhaustOutletRadius : 0.031;
    for (int bank = 0; bank < 2; ++bank) {
        bankDensityRatio_[bank] = outletDensityRatio;
        const double velocity = std::isfinite(state.exhaustVelocity[bank])
            ? std::abs(state.exhaustVelocity[bank]) : 0.0;
        bankMach_[bank] = std::clamp(velocity / hotSoundSpeed, 0.0, 0.8);
        const double ratio = velocity / jetVelocityReference;
        const double ratio2 = ratio * ratio;
        bankJetAmplitude_[bank] = options_.exhaustJetNoiseGain * outletDensityRatio
                                * ratio2 * ratio2;
        const double cutoff = std::clamp(jetStrouhal * velocity / (2.0 * outletRadius), 80.0, 6000.0);
        bankJetWeight_[bank] = (pi2 * cutoff) / (sampleRate_ + pi2 * cutoff);
    }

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
    } else if (exhaustSource_ == ExhaustSource::tailpipe) {
        for (int bank = 0; bank < 2; ++bank) {
            const double derivative = (state.exhaustFlow[bank] - previousBankFlow_[bank]) / dt;
            const double k = pi2 * 6800.0 * dt;
            tailpipeRadiation_[bank] += (derivative - tailpipeRadiation_[bank]) * (k / (1 + k));
            bankRaw_[bank] = 0.02 * tailpipeRadiation_[bank];
        }
    } else if (exhaustSource_ == ExhaustSource::volumeMonopole) {
        // Sample actual outward volume velocity, then band-limit before differentiating
        // at the uniform audio clock. Spatial gain supplies rho_air/(4*pi*r).
        for (int bank = 0; bank < 2; ++bank) {
            bankRaw_[bank] = state.exhaustFlow[bank];
            if (previousTime_ == 0.0) {
                previousBankRaw_[bank] = bankRaw_[bank];
                auto& channel = exhaust_[bank];
                channel.fir.fill(static_cast<float>(bankRaw_[bank]));
                channel.inputLowpass.initializeConstant(bankRaw_[bank]);
                channel.previousInput = bankRaw_[bank];
            }
        }
    } else if (exhaustSource_ == ExhaustSource::outletRadiation) { // monopole strength rho_exit/rho_air * dQ/dt
        const bool firstState = previousTime_ == 0.0;
        for (int bank = 0; bank < 2; ++bank) {
            const double derivative = firstState ? 0.0
                : (state.exhaustFlow[bank] - previousBankFlow_[bank]) / dt;
            bankRaw_[bank] = options_.outletRadiationGain * bankDensityRatio_[bank] * derivative;
        }
    }
    const bool waveguideMode = exhaustSource_ == ExhaustSource::waveguide;
    const bool volumeMonopole = exhaustSource_ == ExhaustSource::volumeMonopole || waveguideMode;
    for (int bank = 0; bank < 2; ++bank) {
        double physicalDelay = 0.0;
        if (exhaustSource_ == ExhaustSource::runner) {
            // Runner pressure arrives after the runner+tail duct flight time.
            // Outlet radiation is defined at the tailpipe exit, so its duct
            // flight time is intentionally zero; the listener direct/ground
            // spatial delays still apply through exhaustDirect_/exhaustGround_.
            physicalDelay = pathResolved
                ? (runnerLength + tailLength) / hotSoundSpeed
                : (runnerLength + tailLength) / soundSpeed;
        }
        exhaustDelaySamples_[bank] = std::max(1.0, physicalDelay * sampleRate_
                                              + bankDelaySeconds_[bank] * sampleRate_);
        travelTimeSeconds_[bank] = (pathResolved && !topology_.bankActive[bank])
            ? 0.0 : physicalDelay + (volumeMonopole ? 0.0 : bankDelaySeconds_[bank]);
    }
    for (int ear = 0; ear < 2; ++ear)
        for (int bank = 0; bank < 2; ++bank)
            exhaustDirectivity_[ear][bank] = options_.exhaustDirectivity
                ? radiationDirectivity(exhaustCosTheta_[ear][bank], bankMach_[bank]) : 1.0;

    // Phase A attack candidate: detect per-cylinder combustion-start events and
    // queue short valve/combustion impulse energy for each exhaust bank. The
    // event amplitude follows the smoothed local runner-pressure level and the
    // current load, so it stays level-consistent across engines and RPM/load
    // conditions instead of relying on a new fixed master gain.
    const bool attackEnabled = options_.exhaustAttackGain > 0.0;
    if (attackEnabled) {
        const double load = std::clamp(std::max(state.pedal, state.throttle), 0.0, 1.0);
        const double loadScale = 0.65 + 0.35 * load;
        std::array<int, 2> bankCylinders{};
        for (int i = 0; i < cylinderCount; ++i)
            ++bankCylinders[static_cast<std::size_t>(std::clamp(state.cylinderBank[i], 0, 1))];
        const double rpmReference = std::max(20.0, std::abs(state.rpm()));
        std::array<double, 2> rateNormalization{};
        for (int bank = 0; bank < 2; ++bank) {
            const double eventsPerSecond = rpmReference * std::max(1, bankCylinders[bank]) / 120.0;
            rateNormalization[static_cast<std::size_t>(bank)] =
                std::sqrt(100.0 / std::clamp(eventsPerSecond, 20.0, 500.0));
        }
        const bool flags = state.engineFlagsValid;
        for (int i = 0; i < cylinderCount; ++i) {
            const int bank = std::clamp(state.cylinderBank[i], 0, 1);
            bool event{};
            if (flags) {
                const bool burning = state.cylinderBurning[static_cast<std::size_t>(i)];
                event = burning && !previousBurning_[static_cast<std::size_t>(i)];
                previousBurning_[static_cast<std::size_t>(i)] = burning;
            } else if (attackAngleValid_ && angleDelta > 0.0) {
                const double offset = cycle * i / cylinderCount;
                const auto phase = [offset](double value) {
                    double phase = std::fmod(value - offset, cycle);
                    return phase < 0.0 ? phase + cycle : phase;
                };
                const double before = phase(previousAngle_);
                const double after = phase(state.angle);
                event = after < before && (before - after) < 0.5 * cycle;
            }
            if (!event) continue;
            const double hashed = std::sin((i + 1) * 12.9898 + cylinderCount * 4.1414) * 43758.5453;
            const double variation = 0.82 + 0.36 * (hashed - std::floor(hashed));
            attackChannels_[static_cast<std::size_t>(bank)].pendingImpulse +=
                loadScale * variation * rateNormalization[static_cast<std::size_t>(bank)];
            ++attackChannels_[static_cast<std::size_t>(bank)].events;
            ++diagAttackEvents_;
        }
    }
    attackAngleValid_ = true;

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
        const double tickTime = static_cast<double>(tick_) / oversampleRate_;
        fir_[writeFir_] = sample(input, velocities, layers, tickTime);
        if (waveguideMode) {
            std::array<double, EngineState::maxAcousticCylinders> mass{}, lift{};
            std::array<double, 2> outletMass{};
            for (int cylinder = 0; cylinder < cylinderCount; ++cylinder) {
                mass[cylinder] = std::lerp(previousValveMassFlow_[cylinder], state.exhaustValveMassFlow[cylinder], t);
                lift[cylinder] = std::lerp(previousValveLift_[cylinder], state.exhaustValveLift[cylinder], t);
            }
            for (int bank = 0; bank < 2; ++bank)
                outletMass[bank] = std::lerp(previousBankMassFlow_[bank], state.exhaustMassFlow[bank], t);
            bankRaw_ = waveguide_->process(mass, lift, outletMass);
        }
        for (int bank = 0; bank < 2; ++bank)
            exhaust_[bank].fir[writeFir_] = static_cast<float>(waveguideMode ? bankRaw_[bank] :
                std::lerp(previousBankRaw_[bank], bankRaw_[bank], t));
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
            const double attackLevelSmoothing = 1.0 - std::exp(-1.0 / (sampleRate_ * 0.15));
            if (attackEnabled) {
                const double attackEnvelopeDecay = std::exp(-1.0 / (sampleRate_ * 0.00070));
                static constexpr std::array<std::uint32_t, 2> attackSeeds{0x94d049bbu, 0xbf58476du};
                for (int bank = 0; bank < 2; ++bank) {
                    auto& attack = attackChannels_[static_cast<std::size_t>(bank)];
                    attack.envelope = attack.envelope * attackEnvelopeDecay + attack.pendingImpulse;
                    attack.pendingImpulse = 0.0;
                    const double noise = gridNoise(6 + bank, attackSeeds[static_cast<std::size_t>(bank)], tickTime);
                    const double drive = noise * attack.envelope;
                    const double bandpassed = attackFilter_.b0 * drive
                                        + attackFilter_.b1 * attack.x1
                                        + attackFilter_.b2 * attack.x2
                                        - attackFilter_.a1 * attack.y1
                                        - attackFilter_.a2 * attack.y2;
                    attack.x2 = attack.x1; attack.x1 = drive;
                    attack.y2 = attack.y1; attack.y1 = bandpassed;
                    const double output = attackLowpass_[static_cast<std::size_t>(bank)].process(bandpassed);
                    attackSpatialDelay_[static_cast<std::size_t>(bank)]
                        [static_cast<std::size_t>(attackSpatialWrite_)] = static_cast<float>(output);
                }
            }
            std::array<float, 2> preIrBank{}, postIrBank{}, inputFiltered{};
            for (int bank = 0; bank < 2; ++bank) {
                auto& channel = exhaust_[bank];
                double smoothed = channel.inputLowpass.process(bankFiltered[bank]);
                if (waveguideMode) {
                    if (!channel.waveguideHfInitialized) {
                        channel.waveguideLowpass = smoothed;
                        channel.waveguideHfGain = waveguideHfTarget_;
                        channel.waveguideHfInitialized = true;
                    }
                    channel.waveguideLowpass += (smoothed - channel.waveguideLowpass)
                        * waveguideLowCoefficient_;
                    channel.waveguideHfGain += (waveguideHfTarget_ - channel.waveguideHfGain)
                        * waveguideHfSmooth_;
                    const double high = smoothed - channel.waveguideLowpass;
                    smoothed = channel.waveguideLowpass + high * channel.waveguideHfGain;
                }
                inputFiltered[bank] = static_cast<float>(smoothed);
                channel.staticDelay[channel.staticWrite] = static_cast<float>(smoothed);
                const double delayed = readRing(channel.staticDelay, channel.staticWrite, exhaustDelaySamples_[bank]);
                channel.staticWrite = (channel.staticWrite + 1) & (outputDelayLength - 1);
                double mixed = 0.0;
                if (volumeMonopole) {
                    // Uniform-clock volume derivative, without the runner noise/derivative model.
                    mixed = (smoothed - channel.previousInput) * sampleRate_;
                    channel.previousInput = smoothed;
                } else if (!stateNoise) {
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
                    mixed = derivative * 0.01 + filtered * channel.airNoise * (1.0 - 0.01);
                } else {
                    // Deterministic state-driven conditioning: fixed propagation
                    // delay (no synthetic jitter) plus band-limited jet noise
                    // with Lighthill U^4 pressure amplitude scaling.
                    channel.dc += (delayed - channel.dc) * dcCoefficient;
                    const double filtered = delayed - channel.dc;
                    const double derivative = (delayed - channel.previousInput) * sampleRate_;
                    channel.previousInput = delayed;
                    static constexpr std::array<std::uint32_t, 2> seeds{0x1f123bb5u, 0x6a09e667u};
                    const double jetRandom = gridNoise(4 + bank, seeds[static_cast<std::size_t>(bank)], tickTime);
                    channel.jetNoise += (jetRandom - channel.jetNoise) * bankJetWeight_[bank];
                    const double jet = bankJetAmplitude_[bank] * channel.jetNoise;
                    mixed = derivative * 0.01 + filtered * (1.0 - 0.01) + jet;
                }
                const float conditioned = static_cast<float>(mixed * gain_[0]);
                const float convolved = options_.exhaustIr == ExhaustIrMode::dry
                    ? conditioned : channel.convolver.process(conditioned);
                preIrBank[static_cast<std::size_t>(bank)] = conditioned;
                postIrBank[static_cast<std::size_t>(bank)] = convolved;
                channel.spatialDelay[channel.spatialWrite] = convolved;
            }
            const double carrier1 = std::cos(angle), carrier1Sin = std::sin(angle);
            const double carrierHalf = std::cos(0.5 * angle), carrierHalfSin = std::sin(0.5 * angle);
            AudioFrame exhaustFrame{};
            std::array<double, 2> attackContribution{};
            for (int ear = 0; ear < 2; ++ear) {
                double signal = 0;
                for (int bank = 0; bank < 2; ++bank) {
                    const auto& channel = exhaust_[bank];
                    const auto& directPath = exhaustDirect_[ear][bank];
                    const auto& groundPath = exhaustGround_[ear][bank];
                    if (volumeMonopole) {
                        if (!pathResolved || topology_.bankActive[bank]) {
                            const auto& direct = direct_[ear][bank];
                            const auto& ground = ground_[ear][bank];
                            const double directivity = options_.exhaustDirectivity ? exhaustDirectivity_[ear][bank] : 1.0;
                            signal += directivity * direct.gain * readRing(channel.spatialDelay, channel.spatialWrite, direct.delay * 0.5);
                            signal += directivity * ground.gain * readRing(channel.spatialDelay, channel.spatialWrite, ground.delay * 0.5);
                        }
                    } else if (options_.exhaustDirectivity) {
                        const double directivity = exhaustDirectivity_[ear][bank];
                        signal += directivity * directPath.gain
                                * readRing(channel.spatialDelay, channel.spatialWrite, directPath.delay);
                        signal += directivity * groundPath.gain
                                * readRing(channel.spatialDelay, channel.spatialWrite, groundPath.delay);
                    } else {
                        signal += directPath.gain * readRing(channel.spatialDelay, channel.spatialWrite, directPath.delay);
                        signal += groundPath.gain * readRing(channel.spatialDelay, channel.spatialWrite, groundPath.delay);
                    }
                }
                if (attackEnabled) {
                    const std::size_t slot = static_cast<std::size_t>(ear);
                    const double detected =
                        attackDetector_.b0 * signal
                        + attackDetector_.b1 * attackDetectorX1_[slot]
                        + attackDetector_.b2 * attackDetectorX2_[slot]
                        - attackDetector_.a1 * attackDetectorY1_[slot]
                        - attackDetector_.a2 * attackDetectorY2_[slot];
                    attackDetectorX2_[slot] = attackDetectorX1_[slot];
                    attackDetectorX1_[slot] = signal;
                    attackDetectorY2_[slot] = attackDetectorY1_[slot];
                    attackDetectorY1_[slot] = detected;
                    attackReference_[slot] += (detected * detected - attackReference_[slot])
                                            * attackLevelSmoothing;
                    if (!(attackReference_[slot] > 0.0)) attackReference_[slot] = 0.0;
                    const double scale = options_.exhaustAttackGain
                        * std::sqrt(attackReference_[slot]) / attackSpatialReferenceGain_;
                    double attackSignal = 0;
                    for (int bank = 0; bank < 2; ++bank) {
                        const auto& directPath = exhaustDirect_[ear][bank];
                        const auto& groundPath = exhaustGround_[ear][bank];
                        const double directivity = options_.exhaustDirectivity ? exhaustDirectivity_[ear][bank] : 1.0;
                        const double ductDelay = exhaustDelaySamples_[bank];
                        attackSignal += directivity * directPath.gain
                            * readRing(attackSpatialDelay_[static_cast<std::size_t>(bank)], attackSpatialWrite_,
                                       directPath.delay + ductDelay);
                        attackSignal += directivity * groundPath.gain
                            * readRing(attackSpatialDelay_[static_cast<std::size_t>(bank)], attackSpatialWrite_,
                                       groundPath.delay + ductDelay);
                    }
                    const double contribution = scale * attackSignal;
                    signal += contribution;
                    attackContribution[slot] = contribution;
                }
                signal = outputLowpass_[ear].process(signal);
                if (ear == 0) exhaustFrame.left = static_cast<float>(signal);
                else exhaustFrame.right = static_cast<float>(signal);
            }
            if (attackEnabled) {
                attackSpatialWrite_ = (attackSpatialWrite_ + 1) & (outputDelayLength - 1);
                diagAttackSquares_ += 0.5 * (attackContribution[0] * attackContribution[0]
                                           + attackContribution[1] * attackContribution[1]);
            }
            for (int bank = 0; bank < 2; ++bank)
                exhaust_[bank].spatialWrite = (exhaust_[bank].spatialWrite + 1) & (outputDelayLength - 1);
            const double peak = std::max(std::abs(exhaustFrame.left), std::abs(exhaustFrame.right));
            diagRawPeak_ = std::max(diagRawPeak_, peak);
            diagRawSquares_ += 0.5 * (static_cast<double>(exhaustFrame.left) * exhaustFrame.left
                                    + static_cast<double>(exhaustFrame.right) * exhaustFrame.right);
            double appliedGain = 0.0;
            if (legacyMastering) {
                exhaustLevelPeak_ = std::max(peak, exhaustLevelPeak_ * 0.999);
                if (exhaustLevelPeak_ > 1e-12) {
                    const double rawGain = std::clamp(exhaustLevelTarget / exhaustLevelPeak_,
                                                      exhaustMinGain, exhaustMaxGain);
                    const double attack = rawGain < exhaustLevelGain_ ? 0.35 : 0.05;
                    exhaustLevelGain_ += (rawGain - exhaustLevelGain_) * attack;
                }
                if (effectiveWeight == 1.0) {
                    appliedGain = exhaustLevelGain_;
                } else if (effectiveWeight == 0.0) {
                    appliedGain = options_.agcBaseGain;
                } else if (!(exhaustLevelGain_ > 0.0)) {
                    appliedGain = 0.0;
                } else {
                    appliedGain = options_.agcBaseGain
                        * std::pow(exhaustLevelGain_ / options_.agcBaseGain,
                                   effectiveWeight);
                }
            } else {
                appliedGain = options_.exhaustStaticGain;
            }
            effectiveGain_ = appliedGain;
            if (appliedGain > 0.0) {
                diagMinGain_ = diagMinGain_ > 0.0 ? std::min(diagMinGain_, appliedGain) : appliedGain;
                diagMaxGain_ = std::max(diagMaxGain_, appliedGain);
            }
            std::array<double, 2> level{exhaustFrame.left * appliedGain,
                                        exhaustFrame.right * appliedGain};
            const double masteredPeak = std::max(std::abs(level[0]), std::abs(level[1]));
            diagMasteredPeak_ = std::max(diagMasteredPeak_, masteredPeak);
            diagMasteredSquares_ += 0.5 * (level[0] * level[0] + level[1] * level[1]);
            if (stateGate) {
                const double fadeOutSeconds = shutdownTailActive_
                    ? shutdownTailFadeOutSeconds : gateFadeOutSeconds;
                const double rate = gateTarget_ > candidateGate_
                    ? 1.0 / (gateFadeInSeconds * sampleRate_)
                    : 1.0 / (fadeOutSeconds * sampleRate_);
                const double delta = std::clamp(gateTarget_ - candidateGate_, -rate, rate);
                candidateGate_ = std::clamp(candidateGate_ + delta, 0.0, 1.0);
            }
            // Suppress 0.5 and 1.0 crank-order rumble after the peak leveler.
            // The carriers use the interpolated crank angle, so the baseband
            // low-pass tracks engine speed without coefficient stepping.
            if (legacyMastering || !rawMastering) {
                const double activeGate = stateGate
                    ? (shutdownTailActive_ ? smoothGate(candidateGate_) : candidateGate_)
                    : runGate_;
                for (int ear = 0; ear < 2; ++ear) {
                    if (options_.notchHalfOrder)
                        level[ear] = exhaustNotch_[ear][0].process(level[ear], carrierHalf, carrierHalfSin);
                    if (options_.notchFirstOrder)
                        level[ear] = exhaustNotch_[ear][1].process(level[ear], carrier1, carrier1Sin);
                    level[ear] *= activeGate;
                }
            }
            const AudioFrame output{
                static_cast<float>(softLimit(base.left + level[0])),
                static_cast<float>(softLimit(base.right + level[1])),
            };
            diagOutputPeak_ = std::max(diagOutputPeak_, std::max(std::abs(double(output.left)), std::abs(double(output.right))));
            diagOutputSquares_ += 0.5 * (static_cast<double>(output.left) * output.left
                                       + static_cast<double>(output.right) * output.right);
            ++diagFrames_;
            diagFinite_ = diagFinite_ && std::isfinite(output.left) && std::isfinite(output.right);
            if (stems) {
                const int index = result.count;
                stems->rawSource[static_cast<std::size_t>(index)] = {
                    static_cast<float>(waveguideMode ? bankRaw_[0] : std::lerp(previousBankRaw_[0], bankRaw_[0], t)),
                    static_cast<float>(waveguideMode ? bankRaw_[1] : std::lerp(previousBankRaw_[1], bankRaw_[1], t))};
                stems->inputFiltered[index] = {inputFiltered[0], inputFiltered[1]};
                stems->outletVolumeFlow[index] = {
                    static_cast<float>(std::lerp(previousBankFlow_[0], state.exhaustFlow[0], t)),
                    static_cast<float>(std::lerp(previousBankFlow_[1], state.exhaustFlow[1], t))};
                stems->outletMassFlow[index] = {
                    static_cast<float>(std::lerp(previousBankMassFlow_[0], state.exhaustMassFlow[0], t)),
                    static_cast<float>(std::lerp(previousBankMassFlow_[1], state.exhaustMassFlow[1], t))};
                stems->preIr[static_cast<std::size_t>(index)] = {preIrBank[0], preIrBank[1]};
                stems->postIr[static_cast<std::size_t>(index)] = {postIrBank[0], postIrBank[1]};
                stems->preMastering[index] = exhaustFrame;
                stems->postMastering[static_cast<std::size_t>(index)] = {
                    static_cast<float>(level[0]), static_cast<float>(level[1])};
                stems->baseMix[static_cast<std::size_t>(index)] = base;
                stems->finalMix[static_cast<std::size_t>(index)] = output;
            }
            result.values[result.count++] = output;
        }
        writeFir_ = (writeFir_ + 1) % firLength;
    }
    previousTime_ = state.time;
    previousAngle_ = state.angle;
    previousFlow_ = flows;
    previousSignal_ = signals;
    previousSpeed_ = speeds;
    previousBankRaw_ = bankRaw_;
    if (waveguideMode) {
        previousValveMassFlow_ = state.exhaustValveMassFlow;
        previousValveLift_ = state.exhaustValveLift;
    }
    for (int bank = 0; bank < 2; ++bank) {
        previousBankFlow_[bank] = state.exhaustFlow[bank];
        previousBankMassFlow_[bank] = state.exhaustMassFlow[bank];
    }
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

WavWriter::WavWriter(const std::filesystem::path& path, int rate, bool float32)
    : rate_(rate), float32_(float32) {
    out_.open(path, std::ios::binary);
    if (!out_) throw std::runtime_error("cannot open WAV output");
    out_.write("RIFF", 4);
    word(0, 4);
    out_.write("WAVEfmt ", 8);
    word(16, 4);
    word(float32_ ? 3 : 1, 2);
    word(2, 2);
    word(rate_, 4);
    word(rate_ * (float32_ ? 8 : 4), 4);
    word(float32_ ? 8 : 4, 2);
    word(float32_ ? 32 : 16, 2);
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
    const std::uint32_t bytesPerFrame = float32_ ? 8 : 4;
    if (frames_ >= (std::numeric_limits<std::uint32_t>::max() - 36) / bytesPerFrame)
        throw std::runtime_error("WAV exceeded RIFF size limit");
    if (float32_) {
        const float values[2]{frame.left, frame.right};
        for (const float value : values) {
            std::uint32_t raw{};
            std::memcpy(&raw, &value, sizeof(raw));
            word(raw, 4);
        }
    } else {
        word(static_cast<std::uint16_t>(pcm16(frame.left)), 2);
        word(static_cast<std::uint16_t>(pcm16(frame.right)), 2);
    }
    ++frames_;
}

void WavWriter::finish() {
    const std::uint32_t bytesPerFrame = float32_ ? 8 : 4;
    out_.seekp(4);
    word(frames_ * bytesPerFrame + 36, 4);
    out_.seekp(40);
    word(frames_ * bytesPerFrame, 4);
    out_.close();
    if (!out_) throw std::runtime_error("cannot finalize WAV output");
}

} // namespace kinetra
