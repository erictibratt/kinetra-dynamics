#include "kinetra/audio.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kinetra {
namespace {

constexpr double soundSpeed = 343.2;
constexpr double airDensity = atmosphere / (gasR * roomTemperature);

double sinc(double x) { return x == 0 ? 1 : std::sin(x) / x; }

} // namespace

Acoustics::Acoustics(int sampleRate, double listenerDistance, double listenerOffset, bool twinIntake)
    : sampleRate_(sampleRate), oversampleRate_(2 * sampleRate), twinIntake_(twinIntake) {
    if (sampleRate != 48000 && sampleRate != 96000) throw std::invalid_argument("audio supports 48 or 96 kHz");
    if (!(listenerDistance > 0.3 && listenerDistance < 5.2 && std::abs(listenerOffset) < 2))
        throw std::invalid_argument("listener outside supported position");
    const std::array sourceX{-0.42, 0.42, twinIntake ? -0.29 : 0.0, 0.29, 0.0};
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
    const std::array frequencies{410.0, 870.0, 1470.0, 2410.0, 3850.0};
    const std::array quality{5.0, 7.0, 8.0, 10.0, 12.0};
    const std::array weights{0.0012, 0.0010, 0.0007, 0.00034, 0.00020};
    for (int i = 0; i < static_cast<int>(modes_.size()); ++i) {
        const double frequency = frequencies[i];
        const double radius = std::exp(-pi * frequency / (quality[i] * oversampleRate_));
        modes_[i] = {0, 0, 2 * radius * std::cos(2 * pi * frequency / oversampleRate_),
                     radius * radius, weights[i] * (1 - radius)};
    }
    double sum = 0;
    constexpr double cutoff = 0.205;
    for (int i = 0; i < firLength; ++i) {
        const double center = i - (firLength - 1) / 2.0;
        const double taper = 0.42 - 0.5 * std::cos(2 * pi * i / (firLength - 1))
                                + 0.08 * std::cos(4 * pi * i / (firLength - 1));
        taps_[i] = 2 * cutoff * sinc(2 * pi * cutoff * center) * taper;
        sum += taps_[i];
    }
    for (auto& tap : taps_) tap /= sum;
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
    const int gasSources = twinIntake_ ? 4 : 3;
    for (int i = 0; i < gasSources; ++i) {
        noiseSeed_ ^= noiseSeed_ << 13;
        noiseSeed_ ^= noiseSeed_ >> 17;
        noiseSeed_ ^= noiseSeed_ << 5;
        const double excitation = static_cast<double>(noiseSeed_) / 2147483648.0 - 1.0;
        const double velocity = std::abs(speed[i]);
        const double cutoff = std::min(5500.0, 120 + 21 * velocity);
        const double weight = (2 * pi * cutoff) / (oversampleRate_ + 2 * pi * cutoff);
        turbulence_[i] += (excitation - turbulence_[i]) * weight;
        const double strength = 0.0025 * velocity * velocity;
        delays_[i][writeDelay_] = static_cast<float>(values[i] * gain_[i >= 2 ? 1 : 0] + gain_[3] * strength * turbulence_[i]);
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
        for (int source = 0; source < gasSources; ++source)
            signal += arrival(source, direct_[ear][source]) + arrival(source, ground_[ear][source]);
        signal += arrival(4,direct_[ear][4])+arrival(4,ground_[ear][4]);
        dc_[ear] += (signal - dc_[ear]) * (2 * pi * 14 / oversampleRate_);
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
    const std::array flows{state.exhaustFlow[0],state.exhaustFlow[1],
                           twinIntake_ ? state.inletFlow[0] : state.intakeFlow,
                           twinIntake_ ? state.inletFlow[1] : 0.0};
    const std::array speeds{state.exhaustVelocity[0],state.exhaustVelocity[1],
                            twinIntake_ ? state.inletVelocity[0] : state.intakeVelocity,
                            twinIntake_ ? state.inletVelocity[1] : 0.0};
    const int gasSources = twinIntake_ ? 4 : 3;
    std::array<double, 5> signals{};
    for (int i = 0; i < gasSources; ++i) {
        const double derivative = (flows[i] - previousFlow_[i]) / dt;
        // Outlet diffraction and the limited near-field bandwidth approximate
        // finite-aperture radiation. The primary signal is dQ/dt of a monopole.
        const double k = 2 * pi * (i >= 2 ? 4700 : 6800) * dt;
        radiation_[i] += (derivative - radiation_[i]) * (k / (1 + k));
        signals[i] = radiation_[i];
    }
    mechanicalDc_ += (state.mechanicalForce - mechanicalDc_) * (dt * 120);
    signals[4] = 0.06 * (state.mechanicalForce - mechanicalDc_)
               + 0.000012 * (state.mechanicalForce - previousForce_) / dt;
    previousForce_ = state.mechanicalForce;
    if (state.valveSeatVelocity > 0) seatImpulse_ += 8 * state.valveSeatVelocity;
    AudioFrames result;
    while ((tick_ + 1) / static_cast<double>(oversampleRate_) <= state.time) {
        ++tick_;
        const double t = (static_cast<double>(tick_) / oversampleRate_ - previousTime_) / dt;
        std::array<double, 5> input;
        std::array<double, 4> velocities;
        for (int i = 0; i < gasSources; ++i) {
            input[i] = std::lerp(previousSignal_[i],signals[i],t);
            velocities[i] = std::lerp(previousSpeed_[i],speeds[i],t);
        }
        input[4] = std::lerp(previousSignal_[4],signals[4],t);
        fir_[writeFir_] = sample(input, velocities, layers);
        if (tick_ % 2 == 0) {
            double left = 0, right = 0;
            int position = writeFir_;
            for (double tap : taps_) {
                left += fir_[position].left * tap;
                right += fir_[position].right * tap;
                if (--position < 0) position = firLength - 1;
            }
            result.values[result.count++] = {static_cast<float>(left), static_cast<float>(right)};
        }
        writeFir_ = (writeFir_ + 1) % firLength;
    }
    previousTime_ = state.time;
    previousFlow_ = flows;
    previousSignal_ = signals;
    previousSpeed_ = speeds;
    return result;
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
