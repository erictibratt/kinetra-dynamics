#include "kinetra/audio.hpp"
#include "kinetra/config.hpp"
#include "kinetra/drive_session.hpp"
#include "kinetra/dyno_curve.hpp"
#include "kinetra/presets.hpp"
#include "kinetra/replay.hpp"
#include "kinetra/scenario.hpp"
#include "kinetra/track_presets.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <string_view>

namespace {

using namespace kinetra;
using Clock = std::chrono::steady_clock;

constexpr std::array scenarios{"start", "cold-idle", "warm-idle", "steady", "slow-sweep", "sweep-8000",
                               "rapid-rev", "full-load", "partial-load", "release", "braking", "limiter",
                               "shutdown", "dyno-hold"};

bool validScenario(std::string_view name) {
    return std::find(scenarios.begin(), scenarios.end(), name) != scenarios.end();
}

double number(std::string_view value) {
    double result{};
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() || !std::isfinite(result))
        throw std::invalid_argument("invalid numeric argument");
    return result;
}

Control scenario(std::string_view name, const EngineState& state) {
    const double t = state.time;
    if(name=="full-load") return fullLoadSweep(state);
    Control input=warmStart(state);
    if (t < 1.05) return input;
    const double settle = t - 1.05;
    const auto ramp = [settle](double duration) { return std::clamp(settle / duration, 0.0, 1.0); };
    const auto govern = [&](double throttle, double target, double base) {
        input.throttle = throttle;
        input.brake = std::clamp(base + 0.36 * (state.rpm() - target), 0.0, 620.0)
                    * std::clamp((state.rpm() - 650) / 650, 0.0, 1.0);
    };
    if (name == "steady") govern(0.42, 3200, 140);
    else if (name == "slow-sweep") govern(0.64, 1300 + 5200 * ramp(6), 180);
    else if (name == "sweep-8000") govern(0.64, 1000 + 7000 * ramp(30), 180);
    else if (name == "rapid-rev") input.throttle = settle < 0.75 ? 0.9 : 0;
    else if (name == "partial-load") govern(0.3, 3000, 115);
    else if (name == "release") input.throttle = settle < 1.25 ? 0.62 : 0;
    else if (name == "braking") {
        input.throttle = settle < 1.1 ? 0.74 : 0;
        input.ignition = settle < 1.1;
        input.brake = 22;
    } else if (name == "limiter") input.throttle = 1;
    else if (name == "shutdown") input.ignition = settle < 0.55;
    return input;
}

void traceHeader(std::ostream& out) {
    out << "time_s,rpm,crank_deg,pedal,throttle,shaft_nm,brake_nm,power_w,fuel_kg,plenum_pa,collector_pa,"
           "collector_k,cyl1_pa,cyl1_k,cyl1_m3,tail0_flow_m3_s,tail1_flow_m3_s,intake_flow_m3_s,limiter,"
           "cyl1_charge_fresh_kg,cyl1_charge_residual_kg,indicated_nm,friction_nm,intake_cam_deg,exhaust_cam_deg,"
           "cyl1_fresh_kg,cyl1_residual_kg,cyl1_fuel_kg,cyl1_internal_energy_j,cyl1_intake_lift_m,cyl1_exhaust_lift_m,"
           "inlet0_flow_m3_s,inlet1_flow_m3_s,plenum0_pa,plenum1_pa,intake_flap_closure\n";
}

void traceRow(std::ostream& out, const Engine& engine) {
    const auto& s = engine.state();
    const auto& cylinder = engine.cylinders().front();
    const auto w = cylinder.state();
    out << s.time << ',' << s.rpm() << ',' << s.angle / degrees << ',' << s.pedal << ',' << s.throttle << ','
        << s.shaftTorque << ',' << s.brakeTorque << ',' << s.power << ',' << s.fuelUsed << ','
        << s.intakePressure << ',' << s.exhaustPressure << ',' << s.exhaustTemperature << ','
        << w.p << ',' << w.temperature(cylinder.variableGas) << ',' << cylinder.volume << ',' << s.exhaustFlow[0] << ','
        << s.exhaustFlow[1] << ',' << s.intakeFlow << ',' << s.limiter << ',' << cylinder.chargeFresh << ','
        << cylinder.chargeResidual << ',' << s.indicatedTorque << ',' << s.frictionTorque << ','
        << s.intakeCamOffset / degrees << ',' << s.exhaustCamOffset / degrees << ','
        << cylinder.gas.fresh << ',' << cylinder.residualMass() << ',' << cylinder.fuel << ',' << cylinder.gas.energy << ','
        << cylinder.intakeLift << ',' << cylinder.exhaustLift << ','
        << s.inletFlow[0] << ',' << s.inletFlow[1] << ',' << s.plenumPressure[0] << ',' << s.plenumPressure[1]
        << ',' << s.intakeFlapClosure << '\n';
}

void driveTraceHeader(std::ostream& out) {
    out << "time_s,x_m,y_m,yaw_deg,speed_m_s,speed_kmh,rpm,gear,target_gear,clutch,throttle,brake,steer,"
           "track_s,lateral_m,laps,lap_time_s,best_lap_s,last_lap_s,off_track,"
           "shaft_nm,clutch_torque_nm,clutch_slip_rad_s,wheel_torque_nm,clutch_locked,"
           "z_m,roll_deg,pitch_deg,load_fl_n,load_fr_n,load_rl_n,load_rr_n,"
           "susp_fl_m,susp_fr_m,susp_rl_m,susp_rr_m,"
           "drive_fl_nm,drive_fr_nm,drive_rl_nm,drive_rr_nm,barrier_contact,"
           "steer_angle_deg,lateral_m_s2,lateral_limit_m_s2,front_slip_deg,"
           "slip_ratio_fl,slip_ratio_fr,slip_ratio_rl,slip_ratio_rr,"
           "lateral_force_fl_n,lateral_force_fr_n,lateral_force_rl_n,lateral_force_rr_n,"
           "driveline_layout,assist_tc,assist_abs,assist_esc,assist_steering,assist_auto_hold,assist_idle\n";
}

void driveTraceRow(std::ostream& out, const DriveSession& session) {
    const auto& vehicle = session.vehicleState();
    const auto telemetry = session.telemetry();
    out << telemetry.time << ',' << vehicle.x << ',' << vehicle.y << ',' << vehicle.yaw / degrees << ','
        << telemetry.speed << ',' << telemetry.speedKmh << ',' << telemetry.rpm << ','
        << telemetry.gear << ',' << telemetry.targetGear << ',' << telemetry.clutch << ','
        << telemetry.throttle << ',' << telemetry.brake << ',' << telemetry.steer << ','
        << session.projection().s << ',' << telemetry.lateral << ',' << telemetry.laps << ','
        << telemetry.lapTime << ',' << telemetry.bestLapTime << ',' << telemetry.lastLapTime << ','
        << (telemetry.offTrack ? 1 : 0) << ','
        << session.engineState().shaftTorque << ',' << session.drivelineOutput().clutchTorque << ','
        << session.drivelineOutput().slip << ',' << session.drivelineOutput().wheelTorque << ','
        << (session.drivelineOutput().locked ? 1 : 0) << ','
        << vehicle.z << ',' << vehicle.roll / degrees << ',' << vehicle.pitch / degrees << ','
        << vehicle.normalLoad[0] << ',' << vehicle.normalLoad[1] << ','
        << vehicle.normalLoad[2] << ',' << vehicle.normalLoad[3] << ','
        << vehicle.suspensionCompression[0] << ',' << vehicle.suspensionCompression[1] << ','
        << vehicle.suspensionCompression[2] << ',' << vehicle.suspensionCompression[3] << ','
        << session.drivelineWheels().wheelTorque[0] << ',' << session.drivelineWheels().wheelTorque[1] << ','
        << session.drivelineWheels().wheelTorque[2] << ',' << session.drivelineWheels().wheelTorque[3] << ','
        << (telemetry.barrierContact ? 1 : 0) << ','
        << telemetry.steeringAngle / degrees << ',' << telemetry.lateralAcceleration << ','
        << telemetry.lateralLimit << ',' << telemetry.frontSlipAngle / degrees << ','
        << vehicle.slipRatio[0] << ',' << vehicle.slipRatio[1] << ',' << vehicle.slipRatio[2] << ',' << vehicle.slipRatio[3] << ','
        << vehicle.lateralForce[0] << ',' << vehicle.lateralForce[1] << ',' << vehicle.lateralForce[2] << ',' << vehicle.lateralForce[3] << ','
        << driveLayoutId(session.driveline().config().layout) << ','
        << (telemetry.assistTractionControl ? 1 : 0) << ','
        << (telemetry.assistAntiLockBrakes ? 1 : 0) << ','
        << (telemetry.assistStability ? 1 : 0) << ','
        << (telemetry.assistSteeringYawRate ? 1 : 0) << ','
        << (telemetry.assistAutoHold ? 1 : 0) << ','
        << (telemetry.assistIdle ? 1 : 0) << '\n';
}

struct AudioStemWriters {
    bool active{};
    std::array<std::unique_ptr<WavWriter>, audioStemCount> writers;

    void open(const std::filesystem::path& directory, int rate, bool float32) {
        if (directory.empty()) return;
        std::filesystem::create_directories(directory);
        for (std::size_t i = 0; i < audioStemCount; ++i)
            writers[i] = std::make_unique<WavWriter>(
                directory / (std::string(audioStemNames[i]) + ".wav"), rate, float32);
        active = true;
    }
    void append(const AudioStemFrames& frames, int count) {
        if (!active) return;
        for (int f = 0; f < count; ++f) {
            const auto index = static_cast<std::size_t>(f);
            writers[0]->append(frames.rawSource[index]);
            writers[1]->append(frames.preIr[index]);
            writers[2]->append(frames.postIr[index]);
            writers[3]->append(frames.postMastering[index]);
            writers[4]->append(frames.baseMix[index]);
            writers[5]->append(frames.finalMix[index]);
            writers[6]->append(frames.inputFiltered[index]);
            writers[7]->append(frames.outletVolumeFlow[index]);
            writers[8]->append(frames.outletMassFlow[index]);
            writers[9]->append(frames.preMastering[index]);
        }
    }
    void finish() {
        if (!active) return;
        for (auto& writer : writers) writer->finish();
    }
};

void printAudioDiagnostics(const Acoustics& mixer, const AudioOptions& options) {
    const auto d = mixer.diagnostics();
    std::cout << std::setprecision(10)
              << "audio_diag mastering=" << audioModeName(options.mastering)
              << " gate_mode=" << audioModeName(options.startupGate)
              << " propagation=" << audioModeName(options.propagation)
              << " noise=" << audioModeName(options.flowNoise)
              << " source=" << audioModeName(options.exhaustSource)
              << " exhaust_ir=" << audioModeName(options.exhaustIr)
              << " exhaust_input_hz=" << options.exhaustInputCutoffHz
              << " notches=" << (options.notchHalfOrder ? "h" : "") << (options.notchFirstOrder ? "f" : "")
              << " directivity=" << (options.exhaustDirectivity ? 1 : 0)
              << " rate_hardening=" << (options.rateHardening ? 1 : 0)
              << " load_mix=" << (options.loadDependentMix ? 1 : 0)
              << " agc_weight=" << options.agcCorrectionWeight
              << " agc_base=" << options.agcBaseGain
              << " modal430_db=" << options.proceduralMode430GainDb
              << " modal430_q=" << options.proceduralMode430QScale
              << " mech_layer=" << options.mechanicalLayerGain
              << " intake_layer=" << options.intakeLayerGain
              << " turbulence_layer=" << options.turbulenceLayerGain
              << " valve_seat=" << options.valveSeatGain
              << " load_mix_intake=" << (options.loadDependentIntakeMix ? 1 : 0)
              << " load_mix_mechanical=" << (options.loadDependentMechanicalMix ? 1 : 0)
              << " shutdown_tail=" << (options.shutdownTail ? 1 : 0)
              << " attack_gain=" << options.exhaustAttackGain
              << " agc_limiter_stabilize=" << (options.agcLimiterStabilize ? 1 : 0)
              << " attack_events=" << d.attackEvents
              << " attack_rms=" << d.attackRms
              << " agc_eff_weight=" << d.effectiveAgcWeight
              << " raw_peak=" << d.rawExhaustPeak << " raw_rms=" << d.rawExhaustRms
              << " mastered_peak=" << d.masteredExhaustPeak
              << " mastered_rms=" << d.masteredExhaustRms
              << " output_rms=" << d.outputRms << " gain_min=" << d.minAppliedGain
              << " gain_max=" << d.maxAppliedGain << " gate=" << d.gateGain
              << " gate_state=" << audioModeName(d.gateState)
              << " active_banks=" << d.activeBanks
              << " travel0_s=" << d.travelTimeSeconds[0]
              << " travel1_s=" << d.travelTimeSeconds[1];
    if (options.exhaustSource == ExhaustSource::waveguide)
        std::cout << " waveguide_hot_k=" << options.waveguideHotTemperature
                  << " waveguide_outlet_k=" << options.waveguideOutletTemperature
                  << " waveguide_planar_hz=" << d.waveguidePlanarLimitHz
                  << " effective_exhaust_input_hz=" << d.effectiveExhaustInputHz;
    std::cout << '\n';
}

int runDrive(EngineConfig cfg, DrivePreset preset, double seconds, unsigned threads, bool cuda, bool autopilot,
             bool acoustics, std::filesystem::path wavFile, std::filesystem::path traceFile,
             std::filesystem::path irFile, AudioOptions audioOptions, AudioMix mix, int rate, double listener,
             double listenerOffset,
             bool audioDiagnostics, bool profileEngine, bool wavFloat, std::filesystem::path recordReplay,
             std::filesystem::path playReplay, std::filesystem::path ghostFile, GearboxType gearbox,
             TrackId track, std::filesystem::path stemDir, DriveAssistSettings assists) {
    Replay playback;
    const bool playing = !playReplay.empty();
    if (playing) playback = loadReplay(playReplay);
    const DriveLayout layout = preset.driveline.layout;
    LapGhost ghost;
    const bool useGhost = !ghostFile.empty();
    if (useGhost && std::filesystem::exists(ghostFile)) ghost = loadLapGhost(ghostFile);
    DriveOptions options;
    options.gearbox = gearbox;
    options.threads = threads;
    options.cuda = cuda;
    options.engineProfiling = profileEngine;
    options.seededBestLap = ghost.lapTime;
    applySteeringOptions(options, preset.steering);
    options.tractionControl = assists.tractionControl;
    options.antiLockBrakes = assists.antiLockBrakes;
    options.stabilityAssist = assists.stabilityAssist;
    options.steeringYawRateAssist = assists.steeringYawRateAssist;
    options.autoHold = assists.autoHold;
    options.idleAssist = assists.idleAssist;
    DriveSession session(std::move(cfg), std::move(preset.driveline), std::move(preset.vehicle),
                         std::move(preset.track), options);
    std::unique_ptr<LapGhostRecorder> ghostRecorder;
    if (useGhost) ghostRecorder = std::make_unique<LapGhostRecorder>(ghost);
    std::unique_ptr<Acoustics> mixer;
    TireAudio tireAudio(rate);
    std::unique_ptr<WavWriter> wav;
    AudioStemWriters stemWriters;
    std::ofstream trace;
    if (acoustics) {
        AcousticsSetup setup;
        setup.rate = rate;
        setup.listenerDistance = listener;
        setup.listenerOffset = listenerOffset;
        setup.impulseResponse = irFile;
        setup.options = audioOptions;
        mixer = makeAcoustics(session.engine().config(), setup);
    }
    if (!wavFile.empty()) wav = std::make_unique<WavWriter>(wavFile, rate, wavFloat);
    stemWriters.open(stemDir, rate, wavFloat);
    if (!traceFile.empty()) {
        trace.open(traceFile);
        if (!trace) throw std::runtime_error("cannot open trace output");
        trace << std::setprecision(10);
        driveTraceHeader(trace);
    }
    const auto start = Clock::now();
    double audioSeconds = 0, audioPeak = 0, squares = 0;
    std::uint64_t audioFrames = 0, clips = 0;
    double nextTrace = 0;
    Replay recorded;
    auto step = [&](const DriverInput& input, double dt, double frameTime) {
        if (!recordReplay.empty()) recorded.frames.push_back({frameTime, dt, input});
        session.advance(input, dt, [&](const EngineState& state) {
            if (!mixer) return;
            const auto begin = Clock::now();
            if constexpr (tireSquealMixEnabled) {
                const auto& vehicle = session.vehicleState();
                const double speed = vehicle.speed();
                tireAudio.excite(tireSquealExcitation(vehicle.slipRatio, vehicle.slipAngle, speed), speed);
            }
            AudioStemFrames stems;
            const auto frames = mixer->update(state, mix, stemWriters.active ? &stems : nullptr);
            audioSeconds += std::chrono::duration<double>(Clock::now() - begin).count();
            stemWriters.append(stems, frames.count);
            for (int i = 0; i < frames.count; ++i) {
                auto frame = frames.values[i];
                if constexpr (tireSquealMixEnabled) {
                    const auto squeal = tireAudio.sample();
                    frame.left += squeal.left;
                    frame.right += squeal.right;
                }
                const double peak = std::max(std::abs(frame.left), std::abs(frame.right));
                audioPeak = std::max(audioPeak, peak);
                if (peak >= 1) ++clips;
                squares += (frame.left * frame.left + frame.right * frame.right) * 0.5;
                ++audioFrames;
                if (wav) wav->append(frame);
            }
        });
        if (ghostRecorder && ghostRecorder->observe(session) && useGhost)
            saveLapGhost(ghostRecorder->best(), ghostFile);
        if (trace.is_open() && session.time() >= nextTrace) {
            driveTraceRow(trace, session);
            nextTrace += 0.005;
        }
    };
    if (playing) {
        for (const auto& frame : playback.frames) step(frame.input, frame.dt, frame.time);
    } else {
        if (!recordReplay.empty()) {
            recorded.frames.reserve(static_cast<std::size_t>(std::ceil(seconds / 0.005)));
        }
        while (session.time() < seconds - 1e-12) {
            DriverInput input = autopilot ? autopilotInput(session) : DriverInput{};
            const double remaining = seconds - session.time();
            const double chunk = std::min(0.005, remaining);
            step(input, chunk, session.time());
        }
        if (!recordReplay.empty()) saveReplay(recorded, recordReplay);
    }
    if (wav) wav->finish();
    stemWriters.finish();
    if (trace.is_open()) {
        trace.close();
        if (!trace) throw std::runtime_error("trace write failed");
    }
    const double wall = std::chrono::duration<double>(Clock::now() - start).count();
    const auto telemetry = session.telemetry();
    const auto& profile = session.engine().profile();
    std::cout << std::setprecision(10)
              << "scenario=drive autopilot=" << (autopilot ? 1 : 0)
              << " gearbox=" << gearboxId(gearbox)
              << " track=" << trackIdName(track)
              << " driveline_layout=" << driveLayoutId(layout)
              << " assist_tc=" << (assists.tractionControl ? 1 : 0)
              << " assist_abs=" << (assists.antiLockBrakes ? 1 : 0)
              << " assist_esc=" << (assists.stabilityAssist ? 1 : 0)
              << " assist_steering=" << (assists.steeringYawRateAssist ? 1 : 0)
              << " assist_auto_hold=" << (assists.autoHold ? 1 : 0)
              << " assist_idle=" << (assists.idleAssist ? 1 : 0)
              << " steering_mode=" << (options.steeringRaw ? "raw" : "assisted")
              << " cells=" << session.engine().cellCount()
              << " backend=" << (cuda ? "cuda" : "cpu")
              << " threads=" << threads << " steps=" << profile.steps
              << " retries=" << profile.retries << " first_order_steps=" << profile.firstOrder << '\n'
              << "sim_s=" << telemetry.time << " wall_s=" << wall
              << " real_time_factor=" << telemetry.time / wall
              << " audio_s=" << audioSeconds << '\n'
              << "final_speed_kmh=" << telemetry.speedKmh << " final_rpm=" << telemetry.rpm
              << " gear=" << telemetry.gear << " clutch=" << telemetry.clutch
              << " laps=" << telemetry.laps << " best_lap_s=" << telemetry.bestLapTime
              << " last_lap_s=" << telemetry.lastLapTime
              << " x_m=" << session.vehicleState().x << " y_m=" << session.vehicleState().y
              << " off_track=" << (telemetry.offTrack ? 1 : 0)
              << " drive_front_nm=" << (session.drivelineWheels().wheelTorque[0] + session.drivelineWheels().wheelTorque[1])
              << " drive_rear_nm=" << (session.drivelineWheels().wheelTorque[2] + session.drivelineWheels().wheelTorque[3]) << '\n';
    if (profileEngine)
        std::cout << "engine_profile stable_s=" << profile.stableSeconds
                  << " coupling_s=" << profile.couplingSeconds
                  << " pipe_s=" << profile.pipeSeconds
                  << " cylinder_s=" << profile.cylinderSeconds
                  << " assisted_groups=" << profile.cpuAssistedGroups << '\n';
    if (!recordReplay.empty())
        std::cout << "replay_recorded_frames=" << recorded.frames.size()
                  << " replay_duration_s=" << recorded.duration() << '\n';
    if (playing)
        std::cout << "replay_played_frames=" << playback.frames.size()
                  << " replay_duration_s=" << playback.duration() << '\n';
    if (ghostRecorder && useGhost)
        std::cout << "ghost_best_lap_s=" << ghostRecorder->best().lapTime
                  << " ghost_samples=" << ghostRecorder->best().samples.size() << '\n';
    if (mixer) {
        std::cout << "audio_frames=" << audioFrames << " peak=" << audioPeak
                  << " rms=" << (audioFrames ? std::sqrt(squares / audioFrames) : 0)
                  << " clipped_frames=" << clips << '\n';
        if (audioDiagnostics) printAudioDiagnostics(*mixer, audioOptions);
    }
    return 0;
}

int run(int argc, char** argv) {
    std::filesystem::path configFile, wavFile, traceFile, irFile, presetFile, writePresetFile, dynoCurveFile, dynoCacheFile;
    std::filesystem::path recordReplayFile, playReplayFile, ghostFile, stemDir, acousticTraceFile;
    std::string enginePreset;
    std::string_view name = "start";
    double seconds = 2.4, fixed = 0, listener = 1.65, listenerOffset = 0.0;
    int rate = 48000;
    unsigned threads = 1;
    bool acoustics = false, cuda = false, drive = false, autopilot = false, profileEngine = false;
    bool audioDiagnostics = false, wavFloat = false;
    GearboxType gearbox = GearboxType::automatic;
    TrackId trackChoice = TrackId::oval;
    bool trackExplicit = false;
    DriveLayout driveLayoutChoice = DriveLayout::allWheelDrive;
    bool driveLayoutExplicit = false;
    DriveAssistSettings assists;
    bool assistExplicit = false;
    SteeringOverrides steeringOverrides;
    AudioOptions audioOptions = audioDefaultOptions();
    for (int i = 1; i < argc; ++i) {
        const std::string_view flag = argv[i];
        if (flag == "--audio-legacy") audioOptions = AudioOptions{};
        else if (flag == "--audio-candidate") audioOptions = audioCandidateOptions();
        else if (flag == "--audio-candidate-full") audioOptions = audioCandidateFullOptions();
        else if (flag == "--audio-candidate-resonance") audioOptions = audioCandidateResonanceOptions();
        else if (flag == "--audio-candidate-attack") audioOptions = audioCandidateAttackOptions();
        else if (flag == "--audio-candidate-dynamics") audioOptions = audioCandidateDynamicsOptions();
        else if (flag == "--audio-candidate-resonance-gentle")
            audioOptions = audioCandidateResonanceGentleOptions();
        else if (flag == "--audio-candidate-attack-gentle")
            audioOptions = audioCandidateAttackGentleOptions();
        else if (flag == "--audio-candidate-dynamics-gentle")
            audioOptions = audioCandidateDynamicsGentleOptions();
        else if (flag == "--audio-candidate-spectral")
            audioOptions = audioCandidateSpectralOptions();
    }
    std::optional<double> targetRpm, pedal;
    AudioMix mix;
    for (int i = 1; i < argc; ++i) {
        const std::string_view key = argv[i];
        if (key == "--help") {
            std::cout << "kinetra_cli [--config FILE | --engine v8|v8-single-intake|inline4|inline6|boxer6] [--scenario NAME] [--seconds S] [--wav FILE] [--trace FILE]\n"
                         "            [--audio] [--rate 48000|96000] [--fixed-dt S] [--listener-distance M] [--listener-offset M] [--layer NAME]\n"
                         "            [--ir FILE.wav] [--source runner|tailpipe|outlet-radiation|volume-monopole|waveguide] [--exhaust-input-hz HZ]\n"
                         "            [--waveguide-hot-k K] [--waveguide-outlet-k K] (waveguide requires dry IR)\n"
                         "            [--mastering legacy|fixed|raw] [--gate legacy|state] [--propagation legacy|path]\n"
                         "            [--noise legacy|state] [--exhaust-ir procedural|dry] [--notches all|none|half|first]\n"
                         "            [--directivity] [--rate-hardening]\n"
                         "            [--audio-legacy|--audio-candidate|--audio-candidate-full|--audio-candidate-resonance|--audio-candidate-attack|--audio-candidate-dynamics]\n"
                         "            [--audio-candidate-resonance-gentle|--audio-candidate-attack-gentle|--audio-candidate-dynamics-gentle|--audio-candidate-spectral]\n"
                         "            [--audio-diagnostics]\n"
                         "            [--exhaust-gain G] [--outlet-gain G] [--jet-gain G] [--intake-gain G]\n"
                         "            [--agc-correction W] [--agc-base-gain G]\n"
                         "            [--modal-430-gain-db DB] [--modal-430-q-scale Q]\n"
                         "            [--mechanical-gain G|--mechanical-db DB] [--intake-layer-gain G|--intake-layer-db DB]\n"
                         "            [--turbulence-layer-gain G|--turbulence-layer-db DB] [--valve-seat-gain G|--valve-seat-db DB]\n"
                         "            [--intake-load-mix on|off] [--mechanical-load-mix on|off] [--shutdown-tail]\n"
                         "            [--attack-gain G] [--agc-limiter-stabilize]\n"
                         "            [--load-mix on|off] [--stem-dir DIR] [--wav-f32] [--acoustic-trace FILE.csv]\n"
                         "            [--drive] [--autopilot] [--profile] [--preset FILE] [--write-preset FILE]\n"
                         "            [--track oval|gp|drag]\n"
                         "            [--driveline awd|rwd|fwd] [--layout awd|rwd|fwd]\n"
                         "            [--no-tc|--no-abs|--no-esc|--no-steering-assist|--no-auto-hold|--no-idle-assist]\n"
                         "            [--tc|--abs|--esc|--steering-assist|--auto-hold|--idle-assist]\n"
                         "            [--assist NAME=on|off] (NAME tc, abs, esc, steering-assist, auto-hold, idle-assist)\n"
                         "            [--steering assisted|raw] [--raw-steering]\n"
                         "            [--steering-grip-margin F] [--steering-assist-limit M_S2]\n"
                         "            [--steering-yaw-rate-assist on|off] [--steering-understeer-gradient G]\n"
                         "            [--steering-smoothing S] [--steering-yaw-rate-gain G] [--steering-yaw-integral-gain G]\n"
                         "            [--steering-yaw-trim-limit RAD]\n"
                         "            [--gearbox dct|manual|sequential|automatic] [--dct|--manual|--sequential|--automatic]\n"
                         "            [--record-replay FILE] [--play-replay FILE] [--ghost FILE]\n"
                         "            [--threads N] [--backend cpu|cuda]\n"
                         "            [--dyno-curve FILE] (full-load dyno curve CSV export)\n"
                         "            [--dyno-cache FILE] (precompute all engine preset dyno curves)\n"
                         "            [--target-rpm RPM --pedal FRACTION] (dyno-hold)\n"
                         "Scenarios:";
            for (const auto option : scenarios) std::cout << ' ' << option;
            std::cout << '\n';
            return 0;
        }
        if (key == "--audio") { acoustics = true; continue; }
        if (key == "--drive") { drive = true; continue; }
        if (key == "--autopilot") { drive = true; autopilot = true; continue; }
        if (key == "--profile") { profileEngine = true; continue; }
        if (key == "--dct") { gearbox = GearboxType::dct; continue; }
        if (key == "--manual") { gearbox = GearboxType::manual; continue; }
        if (key == "--sequential") { gearbox = GearboxType::sequential; continue; }
        if (key == "--automatic") { gearbox = GearboxType::automatic; continue; }
        if (key == "--directivity") { audioOptions.exhaustDirectivity = true; continue; }
        if (key == "--rate-hardening") { audioOptions.rateHardening = true; continue; }
        if (key == "--shutdown-tail") { audioOptions.shutdownTail = true; continue; }
        if (key == "--agc-limiter-stabilize") { audioOptions.agcLimiterStabilize = true; continue; }
        if (key == "--audio-legacy" || key == "--audio-candidate" || key == "--audio-candidate-full"
            || key == "--audio-candidate-resonance" || key == "--audio-candidate-attack"
            || key == "--audio-candidate-dynamics" || key == "--audio-candidate-resonance-gentle"
            || key == "--audio-candidate-attack-gentle" || key == "--audio-candidate-dynamics-gentle"
            || key == "--audio-candidate-spectral") { continue; }
        if (key == "--audio-diagnostics") { audioDiagnostics = true; continue; }
        if (key == "--wav-f32") { wavFloat = true; continue; }
        {
            bool assistFlag = false;
            for (const auto& info : driveAssistPresets) {
                const std::string id(info.id);
                const bool isOff = key == "--no-" + id;
                const bool isOn = key == "--" + id;
                if (!isOff && !isOn) continue;
                setDriveAssistEnabled(assists, info.assist, isOn);
                if (info.assist == DriveAssist::steeringYawRateAssist)
                    steeringOverrides.yawRateAssist = isOn;
                assistFlag = true;
                break;
            }
            if (assistFlag) {
                assistExplicit = true;
                continue;
            }
        }
        if (key == "--raw-steering") { steeringOverrides.raw = true; continue; }
        if (i + 1 == argc) throw std::invalid_argument("missing value for " + std::string(key));
        const auto* value = argv[++i];
        if (key == "--config") configFile = value;
        else if (key == "--engine") enginePreset = value;
        else if (key == "--gearbox") {
            if (!parseGearbox(value, gearbox))
                throw std::invalid_argument("expected gearbox dct, manual, sequential or automatic");
        }
        else if (key == "--preset") presetFile = value;
        else if (key == "--track") {
            if (!parseTrackId(value, trackChoice))
                throw std::invalid_argument("expected track oval, gp or drag");
            trackExplicit = true;
        }
        else if (key == "--driveline" || key == "--layout") {
            if (!parseDriveLayout(value, driveLayoutChoice))
                throw std::invalid_argument("expected driveline awd, rwd or fwd");
            driveLayoutExplicit = true;
        }
        else if (key == "--assist") {
            DriveAssist assist{};
            bool enabled = true;
            if (!parseDriveAssistToggle(value, assist, enabled))
                throw std::invalid_argument(
                    "expected --assist NAME=on|off with NAME tc, abs, esc, steering-assist, auto-hold or idle-assist");
            setDriveAssistEnabled(assists, assist, enabled);
            if (assist == DriveAssist::steeringYawRateAssist)
                steeringOverrides.yawRateAssist = enabled;
            assistExplicit = true;
        }
        else if (key == "--steering") {
            const std::string_view mode = value;
            if (mode == "raw") steeringOverrides.raw = true;
            else if (mode == "assisted") steeringOverrides.raw = false;
            else throw std::invalid_argument("expected steering assisted or raw");
        }
        else if (key == "--steering-grip-margin") steeringOverrides.gripMargin = number(value);
        else if (key == "--steering-assist-limit") steeringOverrides.assistLimit = number(value);
        else if (key == "--steering-yaw-rate-assist") {
            const std::string_view mode = value;
            if (mode == "on") {
                steeringOverrides.yawRateAssist = true;
                assists.steeringYawRateAssist = true;
            } else if (mode == "off") {
                steeringOverrides.yawRateAssist = false;
                assists.steeringYawRateAssist = false;
            } else throw std::invalid_argument("expected steering-yaw-rate-assist on or off");
        }
        else if (key == "--steering-understeer-gradient") steeringOverrides.understeerGradient = number(value);
        else if (key == "--steering-smoothing") steeringOverrides.smoothing = number(value);
        else if (key == "--steering-yaw-rate-gain") steeringOverrides.yawRateGain = number(value);
        else if (key == "--steering-yaw-integral-gain") steeringOverrides.yawIntegralGain = number(value);
        else if (key == "--steering-yaw-trim-limit") steeringOverrides.yawTrimLimit = number(value);
        else if (key == "--write-preset") writePresetFile = value;
        else if (key == "--record-replay") recordReplayFile = value;
        else if (key == "--play-replay") playReplayFile = value;
        else if (key == "--ghost") ghostFile = value;
        else if (key == "--wav") { wavFile = value; acoustics = true; }
        else if (key == "--trace") traceFile = value;
        else if (key == "--dyno-curve") dynoCurveFile = value;
        else if (key == "--dyno-cache") dynoCacheFile = value;
        else if (key == "--scenario") name = value;
        else if (key == "--target-rpm") targetRpm = number(value);
        else if (key == "--pedal") pedal = number(value);
        else if (key == "--seconds") seconds = number(value);
        else if (key == "--fixed-dt") fixed = number(value);
        else if (key == "--listener-distance") listener = number(value);
        else if (key == "--listener-offset") listenerOffset = number(value);
        else if (key == "--ir") irFile = value;
        else if (key == "--source") {
            if (!parseExhaustSource(value, audioOptions.exhaustSource))
                throw std::invalid_argument("expected runner, tailpipe, outlet-radiation, volume-monopole or waveguide exhaust source");
        }
        else if (key == "--mastering") {
            if (!parseMasteringMode(value, audioOptions.mastering))
                throw std::invalid_argument("expected mastering legacy, fixed or raw");
        }
        else if (key == "--gate") {
            if (!parseStartupGateMode(value, audioOptions.startupGate))
                throw std::invalid_argument("expected gate legacy or state");
        }
        else if (key == "--propagation") {
            if (!parsePropagationMode(value, audioOptions.propagation))
                throw std::invalid_argument("expected propagation legacy or path");
        }
        else if (key == "--noise") {
            if (!parseFlowNoiseMode(value, audioOptions.flowNoise))
                throw std::invalid_argument("expected noise legacy or state");
        }
        else if (key == "--exhaust-ir") {
            if (!parseExhaustIrMode(value, audioOptions.exhaustIr))
                throw std::invalid_argument("expected exhaust-ir procedural or dry");
        }
        else if (key == "--notches") {
            const std::string_view mode = value;
            if (mode == "all") { audioOptions.notchHalfOrder = audioOptions.notchFirstOrder = true; }
            else if (mode == "none") { audioOptions.notchHalfOrder = audioOptions.notchFirstOrder = false; }
            else if (mode == "half") { audioOptions.notchHalfOrder = true; audioOptions.notchFirstOrder = false; }
            else if (mode == "first") { audioOptions.notchHalfOrder = false; audioOptions.notchFirstOrder = true; }
            else throw std::invalid_argument("expected notches all, none, half or first");
        }
        else if (key == "--exhaust-input-hz") audioOptions.exhaustInputCutoffHz = number(value);
        else if (key == "--waveguide-hot-k") audioOptions.waveguideHotTemperature = number(value);
        else if (key == "--waveguide-outlet-k") audioOptions.waveguideOutletTemperature = number(value);
        else if (key == "--exhaust-gain") audioOptions.exhaustStaticGain = number(value);
        else if (key == "--outlet-gain") audioOptions.outletRadiationGain = number(value);
        else if (key == "--jet-gain") audioOptions.exhaustJetNoiseGain = number(value);
        else if (key == "--intake-gain") audioOptions.intakeNoiseGain = number(value);
        else if (key == "--agc-correction") audioOptions.agcCorrectionWeight = number(value);
        else if (key == "--agc-base-gain") audioOptions.agcBaseGain = number(value);
        else if (key == "--modal-430-gain-db") audioOptions.proceduralMode430GainDb = number(value);
        else if (key == "--modal-430-q-scale") audioOptions.proceduralMode430QScale = number(value);
        else if (key == "--mechanical-gain") audioOptions.mechanicalLayerGain = number(value);
        else if (key == "--mechanical-db")
            audioOptions.mechanicalLayerGain = std::pow(10.0, number(value) / 20.0);
        else if (key == "--intake-layer-gain") audioOptions.intakeLayerGain = number(value);
        else if (key == "--intake-layer-db")
            audioOptions.intakeLayerGain = std::pow(10.0, number(value) / 20.0);
        else if (key == "--turbulence-layer-gain") audioOptions.turbulenceLayerGain = number(value);
        else if (key == "--turbulence-layer-db")
            audioOptions.turbulenceLayerGain = std::pow(10.0, number(value) / 20.0);
        else if (key == "--valve-seat-gain") audioOptions.valveSeatGain = number(value);
        else if (key == "--valve-seat-db")
            audioOptions.valveSeatGain = std::pow(10.0, number(value) / 20.0);
        else if (key == "--attack-gain" || key == "--exhaust-attack-gain")
            audioOptions.exhaustAttackGain = number(value);
        else if (key == "--load-mix") {
            if (std::string_view(value) == "on") audioOptions.loadDependentMix = true;
            else if (std::string_view(value) == "off") audioOptions.loadDependentMix = false;
            else throw std::invalid_argument("expected load-mix on or off");
        }
        else if (key == "--intake-load-mix") {
            if (std::string_view(value) == "on") audioOptions.loadDependentIntakeMix = true;
            else if (std::string_view(value) == "off") audioOptions.loadDependentIntakeMix = false;
            else throw std::invalid_argument("expected intake-load-mix on or off");
        }
        else if (key == "--mechanical-load-mix") {
            if (std::string_view(value) == "on") audioOptions.loadDependentMechanicalMix = true;
            else if (std::string_view(value) == "off") audioOptions.loadDependentMechanicalMix = false;
            else throw std::invalid_argument("expected mechanical-load-mix on or off");
        }
        else if (key == "--stem-dir") { stemDir = value; acoustics = true; }
        else if (key == "--acoustic-trace") acousticTraceFile = value;
        else if (key == "--backend") {
            const std::string_view backend=value;
            if(backend!="cpu"&&backend!="cuda") throw std::invalid_argument("expected cpu or cuda backend");
            cuda=backend=="cuda";
        }
        else if (key == "--threads") {
            const double n=number(value);
            if(n<1||n>12||std::trunc(n)!=n) throw std::invalid_argument("expected 1 to 12 CPU threads");
            threads=static_cast<unsigned>(n);
        }
        else if (key == "--rate") {
            const auto requested = number(value);
            if (requested != 48000 && requested != 96000) throw std::invalid_argument("expected 48000 or 96000 Hz");
            rate = static_cast<int>(requested);
        } else if (key == "--layer") {
            const std::string_view layer = value;
            mix = {layer == "exhaust", layer == "intake", layer == "mechanical", layer == "turbulence"};
            if (!mix.exhaust && !mix.intake && !mix.mechanical && !mix.turbulence)
                throw std::invalid_argument("expected exhaust, intake, mechanical or turbulence");
        } else throw std::invalid_argument("unknown option " + std::string(key));
    }
    if (!validScenario(name) || !(seconds > 0 && seconds < 600) || fixed < 0)
        throw std::invalid_argument("invalid scenario, duration or fixed timestep");
    validateAudioOptions(audioOptions);
    if (!configFile.empty() && !enginePreset.empty())
        throw std::invalid_argument("cannot combine --config and --engine");
    if (!presetFile.empty() && !drive && writePresetFile.empty())
        throw std::invalid_argument("--preset requires --drive, --autopilot or --write-preset");
    if (trackExplicit && !drive && writePresetFile.empty())
        throw std::invalid_argument("--track requires --drive, --autopilot or --write-preset");
    if (driveLayoutExplicit && !drive && writePresetFile.empty())
        throw std::invalid_argument("--driveline requires --drive, --autopilot or --write-preset");
    if (assistExplicit && !drive)
        throw std::invalid_argument("assist options require --drive or --autopilot");
    if ((!recordReplayFile.empty() || !playReplayFile.empty() || !ghostFile.empty()) && !drive)
        throw std::invalid_argument("replay and ghost options require --drive or --autopilot");
    if (!recordReplayFile.empty() && !playReplayFile.empty())
        throw std::invalid_argument("cannot combine --record-replay and --play-replay");
    if (!playReplayFile.empty() && autopilot)
        throw std::invalid_argument("cannot combine --play-replay with --autopilot");
    if (!dynoCacheFile.empty()) {
        if (drive || !dynoCurveFile.empty() || !configFile.empty() || !enginePreset.empty()
            || !recordReplayFile.empty() || !playReplayFile.empty() || acoustics)
            throw std::invalid_argument("--dyno-cache precomputes all engine presets and only combines with --threads");
        std::vector<DynoCurve> curves;
        const auto cacheStart = std::chrono::steady_clock::now();
        for (const auto& engine : enginePresets) {
            auto presetConfig = loadConfig(engineConfigPath(argv[0], engine.id));
            DynoCurveOptions options;
            options.threads = threads;
            auto curve = computeDynoCurve(presetConfig, std::string(engine.id), std::string(engine.label), options);
            if (!curve.complete || curve.points.empty())
                throw std::runtime_error("dyno cache curve for " + std::string(engine.id) + " did not complete");
            const auto* maxTorque = curve.maxTorquePoint();
            const auto* maxPower = curve.maxPowerPoint();
            std::cout << std::setprecision(10)
                      << "dyno_cache_entry=" << engine.id << " points=" << curve.points.size()
                      << " peak_torque_nm=" << (maxTorque ? maxTorque->torqueNm : 0.0)
                      << " peak_torque_rpm=" << (maxTorque ? maxTorque->rpm : 0.0)
                      << " peak_power_kw=" << (maxPower ? maxPower->powerKw() : 0.0)
                      << " peak_power_hk=" << (maxPower ? maxPower->powerHk() : 0.0)
                      << " peak_power_rpm=" << (maxPower ? maxPower->rpm : 0.0) << '\n';
            curves.push_back(std::move(curve));
        }
        std::ofstream out(dynoCacheFile, std::ios::binary);
        if (!out) throw std::runtime_error("cannot open dyno cache output");
        out << dynoCurveCacheCsv(curves);
        out.close();
        if (!out) throw std::runtime_error("dyno cache write failed");
        const double cacheWall = std::chrono::duration<double>(std::chrono::steady_clock::now() - cacheStart).count();
        std::cout << "dyno_cache=" << dynoCacheFile.string() << " engines=" << curves.size()
                  << " threads=" << threads << " wall_s=" << cacheWall << '\n';
        return 0;
    }
    auto preset = presetFile.empty() ? defaultDrivePreset() : loadDrivePreset(presetFile);
    if (trackExplicit) applyTrackPreset(preset, argv[0], trackChoice);
    if (driveLayoutExplicit) applyDriveLayout(preset, driveLayoutChoice);
    steeringOverrides.applyTo(preset.steering);
    assists.steeringYawRateAssist = preset.steering.yawRateAssist;
    preset.validate();
    if (!writePresetFile.empty()) {
        saveDrivePreset(preset, writePresetFile);
        return 0;
    }
    const auto selectedConfig = !enginePreset.empty() ? engineConfigPath(argv[0], enginePreset)
                                : configFile.empty() ? defaultConfigPath(argv[0]) : configFile;
    auto cfg = loadConfig(selectedConfig);
    if (!dynoCurveFile.empty()) {
        if (drive) throw std::invalid_argument("--dyno-curve cannot be combined with --drive or --autopilot");
        const std::string presetId = !enginePreset.empty() ? enginePreset : selectedConfig.stem().string();
        std::string label = presetId;
        for (const auto& preset : enginePresets)
            if (preset.id == presetId) label = std::string(preset.label);
        DynoCurveOptions options;
        options.threads = threads;
        const auto curveStart = std::chrono::steady_clock::now();
        const auto curve = computeDynoCurve(cfg, presetId, label, options);
        const double curveWall = std::chrono::duration<double>(std::chrono::steady_clock::now() - curveStart).count();
        std::ofstream out(dynoCurveFile);
        if (!out) throw std::runtime_error("cannot open dyno curve output");
        out << std::setprecision(10) << "rpm,torque_nm,power_kw,power_hk\n";
        for (const auto& point : curve.points)
            out << point.rpm << ',' << point.torqueNm << ',' << point.powerKw() << ',' << point.powerHk() << '\n';
        out.close();
        if (!out) throw std::runtime_error("dyno curve write failed");
        const auto* maxTorque = curve.maxTorquePoint();
        const auto* maxPower = curve.maxPowerPoint();
        std::cout << std::setprecision(10)
                  << "dyno_curve=" << presetId << " complete=" << (curve.complete ? 1 : 0)
                  << " points=" << curve.points.size() << " threads=" << threads
                  << " wall_s=" << curveWall << '\n'
                  << "peak_torque_nm=" << (maxTorque ? maxTorque->torqueNm : 0.0)
                  << " peak_torque_rpm=" << (maxTorque ? maxTorque->rpm : 0.0)
                  << " peak_power_kw=" << (maxPower ? maxPower->powerKw() : 0.0)
                  << " peak_power_hk=" << (maxPower ? maxPower->powerHk() : 0.0)
                  << " peak_power_rpm=" << (maxPower ? maxPower->rpm : 0.0) << '\n';
        return 0;
    }
    if (drive && !acousticTraceFile.empty())
        throw std::invalid_argument("acoustic-trace requires a stationary engine scenario");
    if (drive)
        return runDrive(std::move(cfg), std::move(preset), seconds, threads, cuda, autopilot, acoustics,
                        wavFile, traceFile, irFile, audioOptions, mix, rate, listener, listenerOffset, audioDiagnostics,
                        profileEngine, wavFloat, recordReplayFile, playReplayFile, ghostFile, gearbox,
                        trackExplicit ? trackChoice : (presetFile.empty() ? TrackId::oval : inferTrackId(presetFile)),
                        stemDir, assists);
    std::optional<DynoHold> dyno;
    if (name == "dyno-hold") {
        if (!targetRpm || !pedal || *targetRpm <= cfg.idleRpm || *targetRpm >= cfg.limitRpm - 180 ||
            *pedal <= 0 || *pedal > 1 || seconds <= 1.35)
            throw std::invalid_argument("dyno-hold requires RPM above idle and below the limiter band, "
                                        "pedal in (0, 1] and more than 1.35 seconds");
        dyno.emplace(*targetRpm, *pedal);
    } else if (targetRpm || pedal) {
        throw std::invalid_argument("--target-rpm and --pedal require dyno-hold");
    }
    if (name == "cold-idle") cfg.wallTemperature = roomTemperature;
    Engine engine(cfg);
    engine.setThreadCount(threads);
    engine.setCuda(cuda);
    engine.enableProfiling(true);
    std::unique_ptr<Acoustics> mixer;
    std::unique_ptr<WavWriter> wav;
    AudioStemWriters stemWriters;
    std::ofstream trace;
    if (acoustics) {
        AcousticsSetup setup;
        setup.rate = rate;
        setup.listenerDistance = listener;
        setup.listenerOffset = listenerOffset;
        setup.impulseResponse = irFile;
        setup.options = audioOptions;
        mixer = makeAcoustics(cfg, setup);
    }
    if (!wavFile.empty()) wav = std::make_unique<WavWriter>(wavFile, rate, wavFloat);
    stemWriters.open(stemDir, rate, wavFloat);
    if (!traceFile.empty()) {
        trace.open(traceFile);
        if (!trace) throw std::runtime_error("cannot open trace output");
        trace << std::setprecision(10);
        traceHeader(trace);
    }
    std::ofstream acousticTrace;
    if (!acousticTraceFile.empty()) {
        acousticTrace.open(acousticTraceFile);
        if (!acousticTrace) throw std::runtime_error("cannot open acoustic trace output");
        acousticTrace << std::setprecision(10) << "time_s,rpm";
        for (int bank = 0; bank < 2; ++bank)
            acousticTrace << ",outlet" << bank << "_kg_s,outlet" << bank << "_m3_s,outlet"
                          << bank << "_pa,outlet" << bank << "_kg_m3,outlet" << bank << "_k";
        for (int c = 0; c < engine.state().cylinderCount; ++c)
            acousticTrace << ",cyl" << c << "_pa,exhaust" << c << "_lift_m,exhaust" << c << "_kg_s";
        acousticTrace << ",crank_deg";
        for (int c = 0; c < engine.state().cylinderCount; ++c)
            acousticTrace << ",runner" << c << "_in_gauge_pa,runner" << c << "_out_kg_s";
        for (int bank = 0; bank < 2; ++bank)
            acousticTrace << ",collector" << bank << "_pa,tail" << bank << "_in_kg_s";
        acousticTrace << '\n';
    }
    const auto before = engine.inventory();
    const auto start = Clock::now();
    double nextTrace{}, peakRpm{}, peakPressure{}, audioSeconds{}, audioPeak{}, squares{};
    std::uint64_t audioFrames{}, clips{}, limiterSteps{};
    while (engine.state().time < seconds - 1e-12) {
        auto input = dyno ? (*dyno)(engine.state()) : scenario(name, engine.state());
        const double remaining = seconds - engine.state().time;
        if (fixed > 0 && fixed <= remaining) input.fixedStep = fixed;
        engine.step(input, std::min(1.0 / 30000, remaining));
        const auto& state = engine.state();
        if (acousticTrace.is_open()) {
            acousticTrace << state.time << ',' << state.rpm();
            for (int bank = 0; bank < 2; ++bank)
                acousticTrace << ',' << state.exhaustMassFlow[bank] << ',' << state.exhaustFlow[bank]
                              << ',' << state.exhaustOutletPressure[bank] << ',' << state.exhaustOutletDensity[bank]
                              << ',' << state.exhaustOutletTemperature[bank];
            for (int c = 0; c < state.cylinderCount; ++c)
                acousticTrace << ',' << state.cylinderPressure[c] << ',' << state.exhaustValveLift[c]
                              << ',' << state.exhaustValveMassFlow[c];
            const auto path = engine.exhaustPathProbe();
            acousticTrace << ',' << state.angle / degrees;
            for (int c = 0; c < state.cylinderCount; ++c)
                acousticTrace << ',' << state.exhaustRunnerPressure[c] << ',' << path.runnerExitMassFlow[c];
            for (int bank = 0; bank < 2; ++bank)
                acousticTrace << ',' << path.collectorPressure[bank] << ',' << path.tailInletMassFlow[bank];
            acousticTrace << '\n';
        }
        peakRpm = std::max(peakRpm, state.rpm());
        peakPressure = std::max(peakPressure, engine.cylinders().front().state().p);
        if (state.limiter) ++limiterSteps;
        if (mixer) {
            const auto begin = Clock::now();
            AudioStemFrames stems;
            const auto frames = mixer->update(state, mix, stemWriters.active ? &stems : nullptr);
            audioSeconds += std::chrono::duration<double>(Clock::now() - begin).count();
            stemWriters.append(stems, frames.count);
            for (int i = 0; i < frames.count; ++i) {
                const auto frame = frames.values[i];
                const auto peak = std::max(std::abs(frame.left), std::abs(frame.right));
                audioPeak = std::max(audioPeak, static_cast<double>(peak));
                if (peak >= 1) ++clips;
                squares += (frame.left * frame.left + frame.right * frame.right) * 0.5;
                ++audioFrames;
                if (wav) wav->append(frame);
            }
        }
        if (trace.is_open() && state.time >= nextTrace) {
            traceRow(trace, engine);
            nextTrace += 0.00025;
        }
    }
    if (wav) wav->finish();
    stemWriters.finish();
    if (trace.is_open()) {
        trace.close();
        if (!trace) throw std::runtime_error("trace write failed");
    }
    if (acousticTrace.is_open()) {
        acousticTrace.close();
        if (!acousticTrace) throw std::runtime_error("acoustic trace write failed");
    }
    const double wall = std::chrono::duration<double>(Clock::now() - start).count();
    engine.refreshFields();
    const auto after = engine.inventory();
    const auto balance = engine.balance();
    const auto profile = engine.profile();
    const auto state = engine.state();
    const double expected = balance.ambient.energy + balance.fuelSensible + balance.combustion
                          + balance.cylinderHeat + balance.ductHeat - balance.cylinderWork;
    std::cout << std::setprecision(10)
              << "scenario=" << name << " cells=" << engine.cellCount() << " backend=" << (cuda?"cuda":"cpu")
              << " gas_model=" << (engine.config().gasModel==1?"thermal":"constant")
              << " intake_layout=" << engine.config().intakeLayout
              << " threads=" << threads << " steps=" << profile.steps
              << " retries=" << profile.retries << " first_order_steps=" << profile.firstOrder
              << " cpu_assisted_groups=" << profile.cpuAssistedGroups << '\n'
              << "sim_s=" << state.time << " wall_s=" << wall << " real_time_factor=" << state.time / wall
              << " cell_updates_s=" << engine.cellCount() * profile.steps / wall
              << " mean_step_us=" << 1e6 * state.time / profile.steps << '\n'
              << "cfl_s=" << profile.stableSeconds << " cfd_s=" << profile.pipeSeconds
              << " coupling_s=" << profile.couplingSeconds << " thermodynamics_s=" << profile.cylinderSeconds
              << " audio_s=" << audioSeconds << '\n'
              << "final_rpm=" << state.rpm() << " peak_rpm=" << peakRpm << " cyl1_peak_pa=" << peakPressure
              << " exhaust_k=" << state.exhaustTemperature << " limiter_steps=" << limiterSteps << '\n'
              << "mass_residual_kg=" << after.mass - before.mass - balance.ambient.mass - balance.fuel
              << " energy_residual_j=" << after.energy - before.energy - expected << '\n'
              << "ambient_energy_j=" << balance.ambient.energy << " fuel_sensible_j=" << balance.fuelSensible
              << " combustion_j=" << balance.combustion << " cylinder_work_j=" << balance.cylinderWork
              << " cylinder_heat_j=" << balance.cylinderHeat << " duct_heat_j=" << balance.ductHeat << '\n';
    if (cuda) std::cout << "cuda_upload_s=" << profile.cudaUploadSeconds << " cuda_compute_s=" << profile.cudaComputeSeconds
                       << " cuda_download_s=" << profile.cudaDownloadSeconds << " cuda_sync_s=" << profile.cudaSyncSeconds
                       << " cuda_submit_s=" << profile.cudaSubmitSeconds << '\n';
    if (mixer) {
        std::cout << "audio_frames=" << audioFrames << " peak=" << audioPeak
                  << " rms=" << (audioFrames ? std::sqrt(squares / audioFrames) : 0)
                  << " clipped_frames=" << clips << '\n';
        if (audioDiagnostics) printAudioDiagnostics(*mixer, audioOptions);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    try { return run(argc, argv); }
    catch (const std::exception& cause) {
        std::cerr << "Kinetra: " << cause.what() << '\n';
        return 1;
    }
}
