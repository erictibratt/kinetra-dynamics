#pragma once

#include "kinetra/engine.hpp"
#include "kinetra/acoustic_waveguide.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace kinetra {

struct AudioFrame { float left{}, right{}; };
struct AudioMix { bool exhaust{true}, intake{true}, mechanical{true}, turbulence{true}; };

enum class ExhaustSource { runner, tailpipe, outletRadiation, volumeMonopole, waveguide };
enum class MasteringMode { legacy, fixedGain, raw };
enum class StartupGateMode { legacy, stateMachine };
enum class PropagationMode { legacy, pathResolved };
enum class FlowNoiseMode { legacy, stateDriven };
enum class ExhaustIrMode { procedural, dry };
enum class StartupGateState { off, cranking, running, stopped };

// Calibrated static exhaust gain for the fixed-gain mastering candidate.
// Calibrated from legacy AGC gain and raw exhaust levels across idle, holds,
// sweep, limiter, startup and shutdown; see AUDIO_REALISM_PHASE1.md.
inline constexpr double defaultExhaustStaticGain = 0.013;
// Monopole outlet-radiation calibration: source is rho_exit/rho_air * dQ/dt.
// The procedural-IR default matches runner peak levels; the dry-IR candidate
// needs a larger scalar because no modal gain is applied.
inline constexpr double defaultOutletRadiationGain = 0.003;
inline constexpr double candidateOutletRadiationGain = 0.02;
// State-driven flow-noise calibration (amplitude at the reference velocity).
inline constexpr double defaultExhaustJetNoiseGain = 0.02;
inline constexpr double defaultIntakeNoiseGain = 0.0025;
// Phase A candidate defaults (all opt-in; default AudioOptions{} is neutral).
inline constexpr double candidateResonanceMode430GainDb = -4.5;
inline constexpr double candidateResonanceMode430QScale = 0.75;
inline constexpr double candidateDynamicsAgcWeight = 0.5;
inline constexpr double candidateAttackGain = 10.0;
// Phase B gentler listening defaults (all opt-in; Phase A presets and the
// neutral AudioOptions{} defaults are unchanged).
inline constexpr double candidateResonanceGentleMode430GainDb = -3.0;
inline constexpr double candidateResonanceGentleMode430QScale = 0.85;
inline constexpr double candidateDynamicsGentleAgcWeight = 0.75;
inline constexpr double candidateAttackGentleGain = 7.0;

struct AudioOptions {
    MasteringMode mastering{MasteringMode::legacy};
    StartupGateMode startupGate{StartupGateMode::legacy};
    PropagationMode propagation{PropagationMode::legacy};
    FlowNoiseMode flowNoise{FlowNoiseMode::legacy};
    ExhaustSource exhaustSource{ExhaustSource::runner};
    ExhaustIrMode exhaustIr{ExhaustIrMode::procedural};
    bool notchHalfOrder{true};
    bool notchFirstOrder{true};
    bool exhaustDirectivity{false};
    // Explicit 48/96 kHz filter/structural-mode consistency hardening. This is
    // decoupled from the other feature flags so single-feature A/B tests isolate
    // one behavior. Default false preserves the legacy 48 kHz chain exactly.
    bool rateHardening{false};
    // Load-dependent intake/mechanical layer mix applies only with stateDriven flow noise.
    bool loadDependentMix{true};
    double exhaustStaticGain{defaultExhaustStaticGain};
    double outletRadiationGain{defaultOutletRadiationGain};
    double exhaustInputCutoffHz{1900.0}; // independent pre-IR source bandwidth
    // Frozen reference temperature profile of the independent acoustic network.
    double waveguideHotTemperature{700.0};
    double waveguideOutletTemperature{500.0};
    double exhaustJetNoiseGain{defaultExhaustJetNoiseGain};
    double intakeNoiseGain{defaultIntakeNoiseGain};
    // Dynamics experiment (legacy mastering only): scale the legacy AGC gain
    // correction in dB around a shared calibrated base gain. 1.0 is exactly the
    // existing legacy/current-standard AGC; 0.0 is a fixed gain at agcBaseGain.
    // The effective gain is agcBaseGain * (agcGain / agcBaseGain)^weight.
    double agcCorrectionWeight{1.0};
    double agcBaseGain{defaultExhaustStaticGain};
    // Resonance trial: opt-in gain/Q adjustment of the dominant 430 Hz mode in
    // the procedural exhaust impulse response (defaults leave the IR identical).
    double proceduralMode430GainDb{0.0};
    double proceduralMode430QScale{1.0};
    // Detail experiments: linear layer gains for the non-exhaust base mix and
    // the valve-seat impulse component of the mechanical structural layer.
    double mechanicalLayerGain{1.0};
    double intakeLayerGain{1.0};
    double turbulenceLayerGain{1.0};
    double valveSeatGain{1.0};
    // Independent load-dependent layer mixing usable with legacy flow noise.
    bool loadDependentIntakeMix{false};
    bool loadDependentMechanicalMix{false};
    // Opt-in gentle shutdown tail: keep the state gate open through the actual
    // spin-down to 30 RPM and release with a smooth 0.80 s fade so the
    // mechanical/modal ring-out is not cut abruptly.
    bool shutdownTail{false};
    // Phase A candidate A/C controls. All default neutral so the approved
    // standard chain and AudioOptions{} remain bit-identical.
    // Combustion/valve firing-event attack detail layer (1-4 kHz): linear
    // calibration relative to the smoothed local 1-4 kHz exhaust presence
    // level. 0 disables.
    double exhaustAttackGain{0.0};
    // Weighted-AGC limiter stabilization: while the engine limiter is active,
    // blend the effective AGC correction weight toward legacy (1.0) so limiter
    // pulsing stays bounded while normal operation keeps the base weighting.
    bool agcLimiterStabilize{false};
};

// Renderer-independent acoustic topology derived from EngineConfig. The legacy
// profile keeps the calibrated V8 bank offset/asymmetry; pathResolved uses the
// active-bank metadata (removing the inline-4 ghost bank).
struct AcousticTopology {
    int activeBanks{2};
    std::array<bool, 2> bankActive{true, true};
    std::array<double, 2> bankDelaySeconds{0.0, 0.00045};
    std::array<double, 2> bankGain{1.0, 0.86};
    std::array<double, 5> sourceX{-0.42, 0.42, 0.0, 0.29, 0.0};
    std::array<double, 5> sourceHeight{0.29, 0.29, 0.63, 0.63, 0.44};
    bool twinIntake{false};
    bool inlineEvenFire{false};
    bool boxerSix{false};
};

[[nodiscard]] AcousticTopology acousticTopology(const EngineConfig& config);
void validateAudioOptions(const AudioOptions& options);
// Default acoustic chain for the drive app, CLI and bench: the conservative
// legacy-anchored preset (legacy AGC/timbre/source/IR/noise plus state startup
// gate and temperature/path-resolved propagation). The low-level AudioOptions
// struct defaults and explicit `AudioOptions{}` remain the legacy chain for
// reproducible baselines; use --audio-legacy at the application layer.
[[nodiscard]] AudioOptions audioDefaultOptions();
// Conservative repaired candidate: legacy-anchored timbre, source, IR, noise
// and AGC mastering plus only the state startup gate and temperature/path
// propagation (including inline-4 ghost-bank removal).
[[nodiscard]] AudioOptions audioCandidateOptions();
// Original phase-1 experimental composite, kept explicitly reproducible for
// diagnosis/A-B comparison (fixed gain, dry IR, outlet radiation, etc.).
[[nodiscard]] AudioOptions audioCandidateFullOptions();
// Phase A opt-in candidate presets (each starts from audioDefaultOptions()):
//  - resonance: tames the dominant 430 Hz procedural IR mode (gain/Q).
//  - attack: adds the deterministic firing-event 1-4 kHz detail layer.
//  - dynamics: weighted AGC (0.5) with limiter stabilization.
[[nodiscard]] AudioOptions audioCandidateResonanceOptions();
[[nodiscard]] AudioOptions audioCandidateAttackOptions();
[[nodiscard]] AudioOptions audioCandidateDynamicsOptions();
// Phase B gentler listening presets (each starts from audioDefaultOptions()):
//  - resonance-gentle: 430 Hz mode -3.0 dB, Q scale 0.85.
//  - attack-gentle: firing-event detail gain 7.0 (Phase A upper bound 10.0).
//  - dynamics-gentle: weighted AGC 0.75 with limiter stabilization.
//  - spectral: first combined candidate, resonance-gentle + attack-gentle with
//    legacy dynamics (AGC weight 1.0, limiter stabilization off).
[[nodiscard]] AudioOptions audioCandidateResonanceGentleOptions();
[[nodiscard]] AudioOptions audioCandidateAttackGentleOptions();
[[nodiscard]] AudioOptions audioCandidateDynamicsGentleOptions();
[[nodiscard]] AudioOptions audioCandidateSpectralOptions();

// Read-only diagnostics for A/B measurements and validation.
struct AudioDiagnostics {
    double rawExhaustPeak{};
    double masteredExhaustPeak{};
    double outputPeak{};
    double rawExhaustRms{};
    double masteredExhaustRms{};
    double outputRms{};
    double appliedGain{};
    double minAppliedGain{};
    double maxAppliedGain{};
    double gateGain{};
    StartupGateState gateState{StartupGateState::off};
    int activeBanks{};
    std::array<bool, 2> bankActive{};
    std::array<double, 2> travelTimeSeconds{};
    std::array<double, 4> layerGain{};
    std::uint64_t outputFrames{};
    bool finite{true};
    double attackRms{};
    std::uint64_t attackEvents{};
    double effectiveAgcWeight{1.0};
    double waveguidePlanarLimitHz{};
    double effectiveExhaustInputHz{};
};

bool parseMasteringMode(std::string_view text, MasteringMode& mode);
bool parseStartupGateMode(std::string_view text, StartupGateMode& mode);
bool parsePropagationMode(std::string_view text, PropagationMode& mode);
bool parseFlowNoiseMode(std::string_view text, FlowNoiseMode& mode);
bool parseExhaustSource(std::string_view text, ExhaustSource& source);
bool parseExhaustIrMode(std::string_view text, ExhaustIrMode& mode);
std::string_view audioModeName(MasteringMode mode);
std::string_view audioModeName(StartupGateMode mode);
std::string_view audioModeName(PropagationMode mode);
std::string_view audioModeName(FlowNoiseMode mode);
std::string_view audioModeName(ExhaustSource source);
std::string_view audioModeName(ExhaustIrMode mode);
std::string_view audioModeName(StartupGateState state);

// Analytical open-pipe directivity relative to the outlet flow axis:
// D(cosTheta, M) = (1 + cosTheta)/2 / (1 - M cosTheta)^2, with one-sided
// radiation (zero directly upstream of the outlet) and convective amplification
// for downstream radiation. M is the clamped exit Mach number [0, 0.8].
[[nodiscard]] double radiationDirectivity(double cosTheta, double mach);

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

// Optional diagnostic stage/layer capture, filled only when a non-null pointer
// is passed to Acoustics::update(). rawSource/preIr/postIr carry bank 0 on the
// left channel and bank 1 on the right channel; postMastering/baseMix/finalMix
// are the stereo ear signals before/after the final soft limiter. inputFiltered
// is bank-wise after the independent input lowpass; outlet flow stems use
// m^3/s and kg/s, respectively. preMastering is the stereo ear signal before gain.
// For volumeMonopole and waveguide with dry IR, raw/inputFiltered are m^3/s, preIr is m^3/s^2,
// and preMastering approximates Pa. Export these diagnostics as float WAV.
struct AudioStemFrames {
    std::array<AudioFrame, 8> rawSource{}, preIr{}, postIr{};
    std::array<AudioFrame, 8> postMastering{}, baseMix{}, finalMix{};
    std::array<AudioFrame, 8> inputFiltered{}, outletVolumeFlow{}, outletMassFlow{}, preMastering{};
};
inline constexpr int audioStemCount = 10;
inline constexpr std::array<const char*, audioStemCount> audioStemNames{
    "raw-exhaust", "pre-ir", "post-ir", "post-mastering", "base-mix", "final-mix",
    "input-filtered", "outlet-volume-flow", "outlet-mass-flow", "pre-mastering"};

// Inline and boxer even-fire six-cylinder engines use two logical 3-cylinder
// exhaust groups whose pulses must combine evenly into the 3rd-order tone.
[[nodiscard]] inline bool inlineEvenFireLayout(const EngineConfig& config) {
    return config.bankAngle == 0.0 && config.banks.size() == 6;
}
[[nodiscard]] inline bool boxerSixLayout(const EngineConfig& config) {
    return config.bankAngle == 180.0 && config.banks.size() == 6;
}

// Shared construction facade used by the CLI, desktop drive app and test bench.
struct AcousticsSetup {
    int rate{48000};
    double listenerDistance{1.65};
    double listenerOffset{0.0};
    std::filesystem::path impulseResponse;
    AudioOptions options{};
};

class Acoustics {
public:
    explicit Acoustics(int sampleRate = 48000, double listenerDistance = 1.65, double listenerOffset = 0,
                       bool twinIntake = false, bool inlineEvenFire = false, bool boxerSix = false,
                       const AudioOptions& options = {});
    // Configuration-driven constructor: derives layout and topology metadata
    // from EngineConfig. With default options it is bit-identical to the
    // legacy constructor arguments used by the CLI/desktop applications.
    Acoustics(const EngineConfig& config, int sampleRate = 48000, double listenerDistance = 1.65,
              double listenerOffset = 0, const AudioOptions& options = {});
    // Sample intervals must not exceed 1 / 30000 s. Passing a non-null stem
    // capture fills diagnostic stage/layer frames without changing output.
    AudioFrames update(const EngineState& state, AudioMix layers = {},
                       AudioStemFrames* stems = nullptr);
    [[nodiscard]] int rate() const { return sampleRate_; }
    void setExhaustSource(ExhaustSource source);
    [[nodiscard]] ExhaustSource exhaustSource() const { return options_.exhaustSource; }
    // Options are applied before the first update; layout-affecting propagation
    // options must be supplied at construction.
    void configure(const AudioOptions& options);
    [[nodiscard]] const AudioOptions& options() const { return options_; }
    [[nodiscard]] const AcousticTopology& topology() const { return topology_; }
    [[nodiscard]] AudioDiagnostics diagnostics() const;
    void resetDiagnostics();
    // Re-arms the startup gate state machine (used after an engine reset).
    void resetStartupGate();
    [[nodiscard]] StartupGateState startupGateState() const { return gateState_; }
    [[nodiscard]] double startupGateGain() const {
        if (options_.startupGate == StartupGateMode::legacy) return runGate_;
        return shutdownTailActive_ ? smoothGate(candidateGate_) : candidateGate_;
    }
    // Loads a mono or stereo PCM/float WAV impulse response, resamples it to
    // the output rate, trims trailing silence and peak-normalizes it.
    void loadImpulseResponse(const std::filesystem::path& path);
    // Restores the deterministic procedural exhaust/cabin impulse response.
    void useProceduralImpulseResponse();

private:
    void initialize(int sampleRate, double listenerDistance, double listenerOffset, bool twinIntake,
                    bool inlineEvenFire, bool boxerSix, const AudioOptions& options,
                    const AcousticTopology* topology);
    struct Mode {
        double z1{}, z2{}, feedback{}, decay{}, input{};
        double update(double forcing);
    };
    struct Path { double delay{}, gain{}; };
    struct Butterworth4 {
        double a1{}, a2{}, a3{}, a4{}, gain{};
        double x1{}, x2{}, x3{}, x4{}, y1{}, y2{}, y3{}, y4{};
        void setCutoff(double cutoff, double rate);
        void initializeConstant(double value) { x1 = x2 = x3 = x4 = y1 = y2 = y3 = y4 = value; }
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
        double jetNoise{}, jetNoiseWeight{}, jetNoiseAmplitude{}, jetCutoff{};
        double waveguideLowpass{}, waveguideHfGain{1.0};
        bool waveguideHfInitialized{};
        std::uint32_t seed{};
        std::uint64_t noiseGridIndex{};
        double noiseGridPrev{}, noiseGridNext{};
        bool noiseGridInit{};
    };
    // Reduced-order combustion/valve firing-event exhaust attack detail:
    // deterministic 1-4 kHz broadband noise bursts excited at per-cylinder
    // burn-start events (phase-incoherent with the tonal exhaust body).
    struct AttackChannel {
        double envelope{};
        double x1{}, x2{}, y1{}, y2{};
        double pendingImpulse{};
        std::uint64_t events{};
    };
    struct AttackFilter {
        double b0{}, b1{}, b2{}, a1{}, a2{};
    };
    static constexpr int firLength = 47;
    static constexpr int delayLength = 4096;
    static constexpr int outputDelayLength = 4096;
    static double smoothGate(double x) {
        const double t = std::clamp(x, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }
    AudioFrame sample(const std::array<double, 5>& values, const std::array<double, 4>& speed, AudioMix layers,
                      double time);
    [[nodiscard]] double gridNoise(int slot, std::uint32_t seed, double time);
    void applyImpulseResponse(std::vector<float> impulse);
    void buildProceduralImpulseResponse();
    void updateStartupGate(const EngineState& state, double dt, double rpmNow);
    int sampleRate_{}, oversampleRate_{};
    bool twinIntake_{};
    AudioOptions options_{};
    AcousticTopology topology_{};
    double listenerDistance_{1.65}, listenerOffset_{};
    bool inlineEvenFire_{}, boxerSix_{};
    bool configTopologyValid_{};
    AcousticTopology configTopology_{};
    std::optional<EngineConfig> acousticConfig_;
    std::unique_ptr<ExhaustWaveguide> waveguide_;
    std::array<double, EngineState::maxAcousticCylinders> previousValveMassFlow_{}, previousValveLift_{};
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
    std::array<double, 5> modeScale_{1.0, 1.0, 1.0, 1.0, 1.0};
    double seatDecayFactor_{0.32};
    std::array<std::array<Path, 5>, 2> direct_{}, ground_{};
    std::array<std::array<float, delayLength>, 5> delays_{};
    std::array<AudioFrame, firLength> fir_{};
    std::array<double, firLength> taps_{};
    std::array<ExhaustChannel, 2> exhaust_{};
    AttackFilter attackFilter_{};
    AttackFilter attackDetector_{};
    std::array<AttackChannel, 2> attackChannels_{};
    std::array<Butterworth4, 2> attackLowpass_{};
    std::array<double, 2> attackDetectorX1_{}, attackDetectorX2_{}, attackDetectorY1_{}, attackDetectorY2_{};
    std::array<std::array<float, outputDelayLength>, 2> attackSpatialDelay_{};
    std::array<double, 2> attackReference_{};
    double attackSpatialReferenceGain_{0.07};
    int attackSpatialWrite_{};
    std::array<bool, EngineState::maxAcousticCylinders> previousBurning_{};
    bool attackAngleValid_{false};
    double limiterActivity_{};
    double effectiveAgcWeight_{1.0};
    double waveguideLowCoefficient_{}, waveguideHfSmooth_{}, waveguideHfTarget_{1.0};
    double previousRpm_{};
    std::array<std::array<Path, 2>, 2> exhaustDirect_{}, exhaustGround_{};
    std::array<std::array<double, 2>, 2> exhaustCosTheta_{};
    std::array<std::array<double, 2>, 2> exhaustDirectivity_{};
    std::array<double, 2> bankDelaySeconds_{0.0, 0.00045}, bankGain_{1.0, 0.86};
    std::array<double, 2> previousBankRaw_{}, bankRaw_{}, previousBankFlow_{}, tailpipeRadiation_{};
    std::array<double, 2> previousBankMassFlow_{};
    std::array<double, 2> exhaustDelaySamples_{};
    std::array<double, 2> travelTimeSeconds_{};
    std::array<double, 2> bankJetAmplitude_{}, bankJetWeight_{}, bankDensityRatio_{}, bankMach_{};
    std::array<double, 4> mixScale_{1.0, 1.0, 1.0, 1.0};
    std::array<std::uint64_t, 8> gridNoiseIndex_{};
    std::array<double, 8> gridNoisePrev_{}, gridNoiseNext_{};
    std::array<bool, 8> gridNoiseInit_{};
    std::array<std::array<OrderNotch, 2>, 2> exhaustNotch_{};
    double exhaustLevelPeak_{}, exhaustLevelGain_{}, effectiveGain_{};
    double runGate_{}, runHold_{};
    bool runLatched_{}, firstUpdate_{true};
    StartupGateState gateState_{StartupGateState::off};
    double gateTarget_{}, candidateGate_{};
    bool shutdownTailActive_{false};
    std::array<Butterworth4, 2> outputLowpass_{};
    // Diagnostic accumulators.
    double diagRawPeak_{}, diagMasteredPeak_{}, diagOutputPeak_{};
    double diagRawSquares_{}, diagMasteredSquares_{}, diagOutputSquares_{};
    double diagAttackSquares_{};
    double diagMinGain_{}, diagMaxGain_{};
    std::uint64_t diagAttackEvents_{};
    std::uint64_t diagFrames_{};
    bool diagFinite_{true};
};

[[nodiscard]] std::unique_ptr<Acoustics> makeAcoustics(const EngineConfig& config, const AcousticsSetup& setup);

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
    WavWriter(const std::filesystem::path& path, int rate, bool float32 = false);
    ~WavWriter();
    void append(AudioFrame frame);
    void finish();

private:
    void word(std::uint32_t value, int bytes);
    std::ofstream out_;
    std::uint32_t frames_{};
    int rate_;
    bool float32_{false};
};

} // namespace kinetra
