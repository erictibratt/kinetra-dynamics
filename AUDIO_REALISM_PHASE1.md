# Audio realism phase 1 (2026-12-19, Agent 13)

> **Default update (2026-12-19):** after listening to the corrected stereo A/B pairs, the user approved the conservative legacy-anchored preset. `audioDefaultOptions()` now selects it for the drive app, CLI and bench; `--audio-legacy` restores the original byte-identical legacy chain. The historical phase-1 statements below describe the earlier legacy-default checkpoint.

This checkpoint implements the approved P0-1/P0-2/P0-3/P1-1/P1-2/P1-3/P2-1 Phase A/P2-4/P3-1-groundwork audio work behind explicit, additive options. **The current legacy default audio path and the zero-load engine trace are unchanged.** Candidate processing is selected explicitly with `--audio-candidate` or individual flags for A/B testing and listening. No engine physics, ECU/limiter strategy, shift schedule, driveline, track, graphics or driving-assist behavior was modified; road/wind/tire noise, cabin/tunnel/reverb/binaural/Doppler were excluded and not added.

## Options and core API

`include/kinetra/audio.hpp` / `src/audio.cpp` add `AudioOptions`, `AcousticTopology`, `AcousticsSetup`, `makeAcoustics(config, setup)`, `validateAudioOptions`, option parsing/names, `Acoustics::diagnostics()`, `resetDiagnostics()`, `resetStartupGate()` and `startupGateState()/startupGateGain()`. The existing `Acoustics` constructor and `setExhaustSource`/`loadImpulseResponse` APIs remain valid; defaults reproduce legacy byte-for-byte. All flags below are accepted by `kinetra_cli` and by `kinetra_drive.exe` (plus additive advanced gain flags). `--audio-diagnostics` (CLI) prints a read-only `audio_diag ...` line with raw/mastered/output peaks/RMS, applied gain range, gate state, active banks and travel times.

| Area | Option / CLI flag | Values (default first) | Behavior |
|---|---|---|---|
| Mastering P0-2 | `--mastering` | `legacy`, `fixed`, `raw` | `legacy` keeps peak-history AGC (`0.999` decay, target 0.30, attack 0.35/0.05). `fixed` removes AGC and applies calibrated static gain `defaultExhaustStaticGain = 0.013` plus the deterministic `softLimit` safety ceiling (0.97). `raw` uses the same static gain with no AGC, notches, or startup gate (limiter safety remains). |
| Order notches | `--notches` | `all`, `none`, `half`, `first` | Independent 0.5 and 1.0 shaft-order notches; default `all` preserves legacy. |
| Gains | `--exhaust-gain`, `--outlet-gain`, `--jet-gain`, `--intake-gain` | positive floats | Explicit calibration overrides validated (rejects non-finite/non-positive). |
| Startup gate P0-3 | `--gate` | `legacy`, `state` | `state` uses deterministic `off/cranking/running/stopped` state machine (750 RPM catch threshold, 0.18 s hold, 0.28 s fade-in, 0.15 s fade-out) with re-arm after ignition-off, stall, or `resetStartupGate()`; uses read-only `EngineState` flags when valid and falls back to RPM for synthetic states. |
| Propagation P1-1 | `--propagation` | `legacy`, `path` | `path` derives travel time `(runner + tail)/sqrt(gamma*R*T_collector)` from `EngineState::exhaustTemperature`, uses `AcousticTopology` active-bank metadata, centers single-bank inline-4 radiation and disables its ghost bank. Legacy keeps `343.2 m/s` and V8 constants. |
| Exhaust source P1-2 | `--source` | `runner`, `tailpipe`, `outlet-radiation` | `outlet-radiation` uses monopole source `rho_exit/rho_inlet * dQ/dt` from `exhaustFlow`, `exhaustPressure` and `exhaustTemperature` (no 6.8 kHz lowpass); `--outlet-gain` scales it (`0.003` default with procedural IR, candidate preset `0.02` with dry IR). |
| Directivity P1-2 | `--directivity` | off / on | Analytical open-pipe directivity `D(theta,M) = (1+cos(theta))/2 / (1 - M cos(theta))^2`, `M` clamped `[0, 0.8]` from `exhaustVelocity/c_hot`; applied to direct and ground exhaust paths per ear/bank (listener relative to tip axis). |
| Modal IR P1-2 | `--exhaust-ir` | `procedural`, `dry` | `dry` bypasses the 23-mode procedural convolver (duplicate filtering removal); `--ir` + `dry` is rejected explicitly. External WAV IR remains supported in procedural mode. |
| Flow noise P1-3 | `--noise` | `legacy`, `state` | `state` removes synthetic delay jitter and multiplicative air-noise modulation, uses deterministic rate-independent 48 kHz-grid noise, Lighthill `U^4` pressure amplitude for exhaust jet noise (`reference 50 m/s`, Strouhal 0.2 jet cutoff), `U^2` intake turbulence amplitude (`intakeNoiseGain = 0.0025`), zero at zero flow/velocity, and load-dependent intake/mechanical layer mix (intake `0.35 + 0.65*load`, mechanical `0.75 + 0.25*load`). |
| Candidate preset | `--audio-candidate` / `--audio-candidate-full` | flag | **After Agent 14 repair:** `--audio-candidate` is the conservative legacy-anchored preset (`mastering=legacy`, `gate=state`, `propagation=path`, `noise=legacy`, `source=runner`, `exhaust-ir=procedural`, notches on, no directivity, no rate hardening). `--audio-candidate-full` reproduces the original phase-1 composite: `mastering=fixed`, `gate=state`, `propagation=path`, `noise=state`, `source=outlet-radiation`, `exhaust-ir=dry`, `directivity` on, `outletRadiationGain=0.02`, `rateHardening=true`. Individual flags after either preset override any field. See `AUDIO_CANDIDATE_DIAGNOSIS.md`. |

`EngineState` adds read-only `engineFlagsValid`, `ignitionOn`, `starterActive`, `fuelEnabled`, `running`, per-cylinder `cylinderSpark/cylinderFueling/cylinderBurning` and `exhaustOutletRadius` (copied from `tailDiameter/2`). These are computed in `Engine::stage` on CPU for both CPU and CUDA pipe backends; `workerParity` and CUDA `engine_operations` assert flag parity/validity. No physics arithmetic changed.

`kinetra_cli`, `kinetra_drive.exe` and the bench (`desktop_runtime.cpp`) now construct `Acoustics` through the shared `makeAcoustics` facade; existing CLI/desktop options and log keys are preserved (`audio_diag` is additive).

## Calibration

- `defaultExhaustStaticGain = 0.013`: measured legacy diagnostics across the 12-scenario matrix showed raw exhaust peaks `3.3` (idle) to `60.6` (boxer6 hold) and legacy AGC gain `0.0916..0.00499` (gain min includes AGC clamping at 8 during startup). A static gain of `0.013` keeps the worst measured fixed-gain pre-limiter peak near the soft-limiter knee (`63.6 * 0.013 = 0.826`) without AGC; the soft limiter bounds overloads below 0.97. Consequently the fixed-gain chain intentionally has realistic wide dynamic range (idle `-61 dBFS` RMS vs limiter `-27.7 dBFS` in the candidate preset) instead of legacy's flattened `-15..-19 dBFS`; this needs human listening/level-matched comparison.
- `defaultOutletRadiationGain = 0.003` (procedural IR) and `candidateOutletRadiationGain = 0.02` (dry IR): calibrated so outlet-radiation peak levels stay below the limiter knee under the static gain; the scalar accounts for reduced-order spatial/IR gain, not an absolute SPL calibration.
- `exhaustJetNoiseGain = 0.02` at 50 m/s and `intakeNoiseGain = 0.0025` (legacy intake value) are conservative reduced-order calibrations; velocity exponents and elementarity are unit-tested.

## P0-1 regression harness and golden baselines

New scripts:
- `scripts/audio_regression.py`: renders the 12-scenario matrix (V8 start, cold/warm idle, 2500/4000/7800 RPM holds, limiter, shutdown, rapid-rev tip-in/lift, full-load sweep, boxer6/inline4 4000 RPM holds), verifies bit-identical repeated renders, frame count within 2 samples of final simulation time, zero clipped frames and peak margin, measures octave/legacy bands, key crank orders and cycle RMS CV, 10 ms transient envelopes, stereo ILD/correlation/coarse ITD, 48/96 alias residual (`compare_alias`), writes/compares golden JSON baselines, and supports level-matched pair export. Reused windows/constants are documented in the script.
- `scripts/audio_ab_report.py`: writes level-matched mono A/B listening pairs and RMS-matched octave/order deltas between two rendered matrices.
- `tests/audio_baseline_v1.json` and `tests/audio_baseline_candidate_v1.json`: committed golden metric/hash baselines (generated by the commands below, no audio assets committed; captures remain ignored).
- `tests/validation.cpp`: added mode/option rejection, fixed-gain linearity/gain constancy, legacy AGC contrast, soft-limiter fall, raw diagnostic, notch suppression, state gate cold/warm/stall/ignition-off/reset/continuity, propagation travel-time `L/c(T)` 1 % checks, inline-4 ghost-bank removal, inline6/boxer6 path half-order regression, outlet-radiation linearity and zero-flow, directivity analytical 1 dB check, dry-IR modal tail removal, noise zero/velocity exponent (`U^2` intake, `U^4` jet), load-mix, 48/96 frame/candidate repeat/mechanical gain parity, and engine event-flag checks.

Measured harness results (sequential CPU build, 4 threads; host otherwise idle):

| Scenario | Legacy frames / RMS / peak dBFS | Candidate frames / RMS / peak dBFS | Repeat bit-identical L/C | Clip L/C |
|---|---|---|---|---|
| v8-start | 115200 / -16.13 / -9.09 | 115200 / -59.84 / -45.65 | yes / yes | 0 / 0 |
| v8-warm-idle | 288000 / -15.17 / -9.09 | 288000 / -61.31 / -45.65 | yes / yes | 0 / 0 |
| v8-cold-idle | 288000 / -15.60 / -8.84 | 288000 / -61.79 / -44.33 | yes / yes | 0 / 0 |
| v8-hold2500 | 168000 / -17.32 / -8.97 | 168000 / -49.37 / -38.27 | yes / yes | 0 / 0 |
| v8-hold4000 | 168000 / -16.96 / -8.44 | 168000 / -39.44 / -21.78 | yes / yes | 0 / 0 |
| v8-hold7800 | 168000 / -17.50 / -7.88 | 168000 / -28.51 / -3.55 | yes / yes | 0 / 0 |
| v8-limiter | 240000 / -17.57 / -7.54 | 240000 / -27.67 / -3.19 | yes / yes | 0 / 0 |
| v8-shutdown | 240000 / -19.38 / -7.78 | 240000 / -63.47 / -45.65 | yes / yes | 0 / 0 |
| v8-rapid-rev | 192000 / -17.19 / -8.34 | 192000 / -36.90 / -8.32 | yes / yes | 0 / 0 |
| v8-full-load | 384000 / -17.05 / -8.29 | 384000 / -29.26 / -14.33 | yes / yes | 0 / 0 |
| boxer6-hold4000 | 168000 / -16.91 / -8.99 | 168000 / -35.60 / -19.55 | yes / yes | 0 / 0 |
| inline4-hold4000 | 168000 / -15.90 / -8.19 | 168000 / -41.14 / -32.72 | yes / yes | 0 / 0 |

Frame count errors are 0 samples for every scenario; legacy WAV hashes in `tests/audio_baseline_v1.json` reproduce the pre-change baseline (e.g. v8-warm-idle `7270AC0E...37C1`). Zero-load V8 start trace remains `3,963,205` bytes SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`.

A/B level-matched pair files were written under ignored `captures/audio-ab/{scenario}-{legacy,candidate}.wav` with report `captures/audio-ab/ab-report.json`. Candidate-to-legacy RMS gain to match: +46.2 dB idle, +32.1 dB 2500 RPM, +22.7 dB 4000 RPM, +11.3 dB 7800 RPM, +10.4 dB limiter, +43.7 dB start, +44.1 dB shutdown, +18.9 dB boxer6 hold, +25.2 dB inline4 hold. RMS-matched octave-band deltas are large (e.g. V8 4000 RPM 63 Hz -10.7, 1 kHz +10.6, 2 kHz +12.9, 8 kHz -25.0 dB; boxer6 4000 RPM 2 kHz +22.2, 8 kHz -20.2 dB) because the candidate exposes physical dynamic range, removes the procedural modal IR, and changes propagation/source filtering. These are objective differences, not listening claims; human listening of the matched pairs is required before any default switch.

P3-1-groundwork reference comparison (external files under ignored `captures/reference-audio/`, not committed): level-matched octave-band deltas against the free Freesound references using 3 s windows without clipping (R8 window 8-11 s idle; candidate/legacy v8-warm-idle window 2-5 s; Porsche 911 boxer window 4-8 s; boxer6 warm idle 2-5 s). Note the R8 file has 8,417 clipped samples elsewhere and lossy/unsynchronized RPM/mic geometry; results are qualitative shape checks only:

- R8 idle window: legacy reference-RMS gain +33.6 dB (2 kHz -14.5 dB, 4 kHz -13.8 dB); candidate gain -14.8 dB (500 Hz +1.3, 1 kHz +1.1, 2 kHz +0.8, 4 kHz -13.1, 8 kHz -11.0 dB), i.e. candidate mid-range shape is closer in this window but highs are low.
- Porsche boxer idle window: legacy gain +18.9 dB (250 Hz +10.3, 500 Hz +5.7, 1 kHz +6.6, 8 kHz -7.6 dB); candidate gain -23.0 dB (250 Hz +17.0, 1 kHz +14.1, 4 kHz -4.6, 8 kHz -18.8 dB). Unsynchronized windows/spectra; not an absolute calibration.

## P2-4 48/96 kHz alias and bandwidth hardening

First measurement of the legacy new chain showed large 48/96 residuals (`-34.6/-35.7/-34.9 dBFS` residual, `-20.8/-20.2/-18.6 dB` relative to reference RMS for warm-idle/hold4000/limiter), with differing gains (~0.88-0.91) and tiny deterministic noise coherence. Investigating the candidate chain found three rate-dependent causes: (1) the output lowpass cutoff was `0.45 * sampleRate` (21.6 kHz at 48 kHz but 43.2 kHz at 96 kHz), and the base decimator cutoff scaled with oversample rate; (2) the direct-form structural mechanical resonators' peak gain scales as `1/sin(2*pi*f/oversampleRate)` (mechanical layer was 6 dB louder at 96 kHz); (3) stochastic noise was drawn per output/oversample tick, so 48 and 96 kHz sequences were uncorrelated.

For non-legacy chains (`legacyChain_ == false`), the candidate fixes these: fixed physical decimator cutoff (19.68 kHz at both rates), fixed 18 kHz output lowpass, rate-normalized structural mode gain `sin(theta_current)/sin(theta_48k)` and time-based seat-impulse decay, and deterministic noise on a fixed 48 kHz grid linearly interpolated to the local rate. Legacy behavior remains bit-identical. Measured after hardening:

| Alias comparison | Legacy residual (dBFS / relative dB) | Candidate residual (dBFS / relative dB) | Improvement |
|---|---|---|---|
| v8-warm-idle | -34.62 / -20.77 | -98.56 / -35.55 | -63.9 dB absolute / 14.8 dB relative |
| v8-hold4000 | -35.65 / -20.22 | -66.62 / -28.40 | -31.0 dB absolute / 8.2 dB relative |
| v8-limiter | -34.94 / -18.60 | -53.53 / -26.44 | -18.6 dB absolute / 7.8 dB relative |

Candidate 48/96 WAV pairs have 0 clipped frames and frame-count deltas ≤1 sample; mechanical layer 96/48 RMS ratio is within 0.5 dB in validation. Residuals include the 40-tap comparison decimator, filter response differences and remaining stochastic/interpolation differences, not pure Nyquist aliasing; absolute residual is ≤ -60 dBFS for idle/hold4000 and relative improvement is >6 dB for all three scenarios. 48 kHz remains the desktop default; 96 kHz is offline analysis via `--rate 96000`.

## Performance

Sequential CPU release build, 4 threads, V8 dyno-hold 4000 RPM 3.5 s (`--wav` output, host otherwise idle): legacy `audio_s = 0.203 s` (~0.058 s per simulated second); full `--audio-candidate` `audio_s = 0.099 s` (~0.028 s per simulated second; dry IR skips convolution while state noise/grid work is cheap). Both are within the ~0.10 s/sim-s budget; no per-update heap allocations were added.

## Validation

- CPU `scripts/build.ps1 -ToolchainRoot ../Fluid Sim 3D/.tools -Test -Install`: final 2/2 passed (`validation` 158.94 s, `engine_operations` 6.94 s).
- CUDA `scripts/build.ps1 -Cuda -Test ...`: final 4/4 passed (`validation` 159.34 s, `engine_operations` 6.88 s, `cuda_parity` 0.27 s, `cuda_engine_conservation` 8.92 s, total 175.42 s). An earlier CUDA-only assertion requiring `starterActive` at 0.14 s was relaxed to `starterActive || running` because the engine had already caught. No CUDA pipe/physics code changed; shared `EngineState` flag fields are CPU-produced and verified.
- Reproduction commands (from the worktree, with captures ignored):
  - `python scripts/audio_regression.py --exe out/kinetra_cli.exe --output captures/audio-regression/legacy --label legacy --audio-args="--audio-legacy" --threads 4 --write-baseline tests/audio_baseline_v1.json --alias`
  - `python scripts/audio_regression.py --exe out/kinetra_cli.exe --output captures/audio-regression/candidate --label candidate --audio-args=--audio-candidate-full --threads 4 --write-baseline tests/audio_baseline_candidate_full_v1.json --alias` (phase-1 composite; Agent 14 conservative baseline now uses `tests/audio_baseline_candidate_v1.json`, see addendum)
  - `python scripts/audio_ab_report.py --legacy-dir captures/audio-regression/legacy --candidate-dir captures/audio-regression/candidate --output captures/audio-ab --json captures/audio-ab/ab-report.json`
  - `out/kinetra_cli.exe --engine v8 --scenario start --seconds 2.4 --threads 4 --trace captures/final-zero-load.csv` (SHA-256 `782E729B...D372F`)
  - `out/kinetra_cli.exe --engine v8 --scenario dyno-hold --target-rpm 4000 --pedal 0.55 --seconds 3.5 --threads 4 --audio --audio-candidate --audio-diagnostics --wav captures/cand.wav`
  - `python scripts/audio_regression.py --compare-reference captures/audio-regression/candidate/v8-warm-idle.wav --reference-file "<R8 WAV>" --reference-begin 8.0 --reference-end 11.0 --candidate-begin 2.0 --candidate-end 5.0 --json captures/audio-ab/ref-r8-candidate.json`

## A/B limitations and remaining P3-1 gaps

- **No human listening/panel yet**: matched-level pairs and objective deltas exist, but naturalness/sportiness/comfort, startup/limiter/overrun transients, and whether the fixed-gain candidate should become default require human listening (ideally blind MUSHRA/paired comparison).
- **Reference recordings are unsynchronized and not absolute-calibrated**: no synchronized RPM/torque, microphone distance/angle/gain or stock R8 exhaust documentation; R8 Freesound contains clipping; other downloaded references are lossy and were not used for quantitative comparison; all remain external ignored files.
- **Reduced-order models**: outlet radiation is a compact monopole with density/temperature scaling, not full CFD far-field radiation; directivity is a low-order analytical law without frequency/ka dependence or measured multi-angle validation; dry IR removes modal coloration but changes absolute level (needs explicit gain/level calibration); fixed-gain mastering has large idle-to-limiter dynamic range (no slow state-driven gain implemented).
- **Not implemented (explicitly out of scope or later phases)**: P1-4 listener/binaural/Doppler, P1-5 road/wind/tire noise or squeal retune, P2-1 Phase B physics/ECU per-cylinder event strategies, P2-2 junction/crossover network, P2-3 body/cabin/tunnel transfer, P3-1 measured Audi R8 campaign/psychoacoustic panel. Per-cylinder flags are exposed read-only and not yet used for per-cylinder audio gating.
- **Alias metric caveat**: `compare_alias` uses a simple 40-tap decimation and includes interpolation/stochastic differences; dedicated sweep/bandwidth and loopback measurements on target hardware remain.

## Coordinator integration verification (2026-12-19)

- Merged Agent 13 (`bf1e170`) into `master`; the test binary staged in the agent branch was discarded so `out/kinetra_drive.exe` was rebuilt from the combined release sources.
- CPU `scripts/build.ps1 -Test`: **2/2 passed** (`validation` 158.59 s, `engine_operations` 7.03 s).
- CUDA `scripts/build.ps1 -Cuda -Test -Install`: **4/4 passed** (`validation` 158.16 s, `engine_operations` 7.00 s, `cuda_parity` 0.26 s, `cuda_engine_conservation` 10.62 s) and installed the combined `out/` release binaries.
- V8 zero-load `start` trace (2.4 s, 4 threads): `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` ? unchanged.
- Four-camera desktop smoke (`scripts/drive3d_smoke.ps1 -Exe out/kinetra_drive.exe -Config configs/v8.json -Seconds 5 -Threads 10`): chase/front/orbit/engine all `exit=0 ok=True`, `59.87-60.01 FPS`, physics `0.99986-1.00000x`, `0` underrun blocks, no error.
- Installed CLI candidate sanity (`--engine v8 --scenario warm-idle --seconds 1 --threads 4 --audio --audio-candidate --audio-diagnostics --wav`): `audio_frames=48000`, `clipped_frames=0`, `audio_s=0.0267`, diagnostics report `mastering=fixed gate_mode=state propagation=path noise=state source=outlet-radiation exhaust_ir=dry notches=hf directivity=1`.
- Listening pairs and report copied to `captures/audio-ab/` in the main repository (ignored); at this historical phase-1 checkpoint legacy remained the default. The user later approved the conservative preset after stereo listening; `audioDefaultOptions()` now selects it and `--audio-legacy` restores legacy.

## Agent 14 addendum: candidate rejection, diagnosis and conservative repair (2026-12-19)

The user listened to the phase-1 level-matched pairs and rejected the composite (`"Legacy låter bra. Candidate låter riktigt dålig."`). The diagnosis, corrected float-domain stereo A/B export, single-feature isolation matrix, code defects and conservative repaired preset are recorded in [AUDIO_CANDIDATE_DIAGNOSIS.md](AUDIO_CANDIDATE_DIAGNOSIS.md). Changes relative to the phase-1 description above:

- `--audio-candidate` (now also the application default via `audioDefaultOptions()`) selects `audioCandidateOptions()`: legacy AGC mastering, runner source, procedural modal IR, legacy flow noise, both notches, no directivity and no coupled rate hardening, plus only the state startup/shutdown gate and path/temperature-resolved propagation. Legacy remains byte-identical and is available via `--audio-legacy`.
- The original phase-1 composite is preserved exactly as `--audio-candidate-full` (`audioCandidateFullOptions()`), with its old baseline retained as `tests/audio_baseline_candidate_full_v1.json`; the new conservative baseline is `tests/audio_baseline_candidate_v1.json`.
- New explicit `--rate-hardening` (decoupled from feature flags; default false), `--load-mix on|off` and `--wav-f32` options. Fixed defects: legacy mastering + state gate muted exhaust (`runGate_` vs `candidateGate_`), legacy mastering ignored notch toggles, state gate cut ignition-off run-down immediately, and the old mono 16-bit matched-pair export lowered both clips to the quiet candidate's level. New `scripts/audio_isolation.py` renders float stereo, level-matches before quantization with TPDF dither and keeps un-matched float renders.
- Measured conservative-candidate metrics, validation, zero-load parity and performance are in [AUDIO_CANDIDATE_DIAGNOSIS.md](AUDIO_CANDIDATE_DIAGNOSIS.md).
