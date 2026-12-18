# Handoff

Last updated: 2026-12-17.
Read `AGENTS.md`, `PROJECT_PLAN.md`, `PROGRESS.md`, `NEXT_STEPS.md` and the relevant reports before changing a subsystem. This file records the state at handoff, not a second source of truth for physics results.

## Current state

The project is a working native Windows engine test bench with an OpenGL 3D drivetrain-focused car simulator built on top of it (`CAR_SIM_PLAN.md`). The previous committed checkpoints are `Add Windows playback latency probe and long-run audio diagnostics` on top of `c3a62a9` and `Keep validated CFD optimizations and hybrid-core worker defaults` (`65d9885`). On top of `65d9885`, the audio chain upgrade (`0b79c21`), driveline core (`e49ae82`), tire/vehicle/track cores (`cea7781`), playable drive baseline (`5b01d09`), 14-DOF 3D vehicle/AWD/3D-track core (`5521121`), OpenGL 3D app (`04c5361`), barrier handling (`80cc704`) and steering/auto-hold/idle-governor/drivetrain-view/graphics/pacing fixes (`c44e73b`) were added; this checkpoint adds the cornering-balance/understeer fix while preserving zero-load physics parity; see the sections below, `CAR_SIM_PLAN.md` and `DRIVELINE_PLAN.md`.

The items carried over from the earlier session are:

- `src/win_audio.hpp`, `src/win_audio.cpp`: WaveOut playback moved out of `desktop_runtime.cpp` into a static library shared with the new command. Device queue is sized by `playbackBufferCount` to hold at least 32 ms (6 buffers at 256 frames, 3 at 512 and 1024). Adds a separate `queueDrains()` counter for intervals where the whole device queue ran dry. Starved frame blocks remain reported by `underruns()`.
- `include/kinetra/audio_probe.hpp`: analytic chirp plus normalized cross-correlation search, used by the unit test and the Windows tool.
- `src/win_audio_latency.cpp`: `kinetra_latency` command. Maps a WaveOut device ID to its Windows endpoint with `DRV_QUERYFUNCTIONINSTANCEID(SIZE)`, captures the endpoint mix format through timestamped WASAPI render loopback (or an explicit `--input` endpoint), inserts chirps into the same `AudioRing`/`WavePlayer` path as the desktop, and reports per-trial latency, correlation, ring depth, capture discontinuities, timestamp errors, starved blocks and device queue drains.
- `tests/validation.cpp`: `playbackLatencyProbe` resamples a 48 kHz marker to 44.1 kHz, inverts and attenuates it, mixes it into interference and checks exact recovery, correlation > 0.97, rejection of interference alone and rejection of out-of-window searches.
- `CMakeLists.txt`, `scripts/build.ps1` (adds the Windows SDK `winrt` include directory used by the C++/WinRT headers pulled in by the WASAPI tool), `README.md`, `ARCHITECTURE.md`, `AUDIO_QUALITY.md`, `VALIDATION.md`.

This session additionally changed:

- `src/win_audio_latency.cpp`: `--devices` now prints UTF-8 instead of using `std::wcout`, so non-ASCII device names survive piping/redirection.
- `AUDIO_QUALITY.md`: measured latency matrix, throughput/underrun section.
- `BENCHMARKS.md`: twin-inlet real-time check and 30/60/120 s runs, memory samples.
- `VALIDATION.md`: playback latency test results; moved the intake-topology flap paragraphs back above `Held-speed acoustics` where they belong.
- `PROGRESS.md`, `NEXT_STEPS.md`: updated findings and priorities.

## Build and test status (verified this session)

Toolchain used: `../Fluid Sim 3D/.tools` via `-ToolchainRoot`. No compiler is on the default `PATH`.

```powershell
./scripts/build.ps1 -Test -Install -ToolchainRoot '../Fluid Sim 3D/.tools'
./scripts/build.ps1 -Cuda -Test -Install -ToolchainRoot '../Fluid Sim 3D/.tools'
```

- CPU build: 2/2 tests pass (`validation` 15.91 s, `engine_operations` 6.82 s).
- CUDA build (arch 86): 4/4 tests pass (`validation` 16.03 s, `engine_operations` 6.76 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.18 s).
- `out/` contains the installed CUDA-enabled release (`kinetra.exe`, drivetrain-focused 3D OpenGL `kinetra_drive.exe`, `kinetra_cli.exe`, `kinetra_bench.exe`, `kinetra_latency.exe`, `configs/r8-oval.json` and other configs).
- Latest 3D desktop verification: installed `out/kinetra_drive.exe` 45 s autopilot with preset/ghost completed lap 26.0273 s, 1.000000× physics, 60.00 FPS average, render CPU 2.26 ms, 0 starved audio blocks; 120 s long run completed 4 laps with flying best 23.9066 s, 0.999999× physics, 59.99 FPS, 0 starved/drains, stable ~111–115 MiB working set; `scripts/drive3d_smoke.ps1` chase/front/orbit/engine all pass at ~60 FPS with 0 starved blocks.
- Warnings: only the pre-existing C4324 padding warning in `src/engine.cpp` (`Engine::Dispatch::Group`).

## Selectable DCT, manual, sequential and automatic gearboxes (2026-12-18)

- Interactive 3D drive now defaults to **DCT** and offers selectable gearboxes through a GEARBOX HUD selector (click/F2 menu), log field `gearbox=`, and command-line `--gearbox dct|manual|sequential|automatic` plus `--dct`/`--manual`/`--sequential`/`--automatic` aliases. Autopilot defaults to automatic unless a gearbox is explicitly specified; headless CLI defaults to automatic and accepts the same flags.
- Behavior: DCT automatic sport schedule with 0.035 s shifts, partial-throttle handover and clutch-free E/Q overrides that pause automatic shifts for 3 s (reduced-order dual-clutch control on the shared driveline); MANUAL retains E/Q with required Shift clutch and 0.08 s shifts; SEQUENTIAL shifts on E/Q without a clutch at 0.05 s with Shift as optional free-rev clutch; AUTOMATIC retains the existing sport schedule and ignores E/Q. Gearbox changes restart the driving session and refresh HUD guidance/meshes.
- Verification: validation adds gearbox catalog parse/reject and DCT auto-shift/override coverage (DCT launch 81.68 km/h in 2nd, auto upshift 6950.36 RPM, clutch-free downshift override completes inside 0.04 s) alongside sequential and full-manual checks. Installed posted-key UI runs: default DCT reached gear 2 (`112.25 km/h`, `60.004` FPS, physics `0.979x`, 0 underruns, 0 off-track); F2 twice -> SEQUENTIAL and E without Shift reached gear 2 (`60.057` FPS, physics `1.000x`, 0 underruns); F2 once -> MANUAL rejected E without Shift, staying gear 1 (`59.997` FPS, physics `1.000x`, 0 underruns). Installed 45 s V8 oval autopilot (`gearbox=automatic`): lap `25.44720 s`, `off_track=0`, physics `0.99994x`, `59.994` FPS, 0 underruns/drains, no error. Four-camera smoke all exit 0/`ok=True`, 59.99-60.01 FPS, 0 starved blocks. CPU 2/2 and CUDA 4/4 pass; V8 zero-load trace `29BC1ACB...9940F2` unchanged.

## Manual sequential gearbox and Shift clutch (2026-12-18)

- Interactive `kinetra_drive.exe` now defaults to a manual sequential 6-speed: hold **Shift** to disengage the clutch, press **E** to shift up or **Q** to shift down while Shift is held, release **Shift** to re-engage; unclutched E/Q requests are rejected and the automatic shift schedule is disabled. Released-clutch launch/coasting/anti-stall assist prevents stalling without changing gears. `--automatic` selects the sport automatic for interactive driving, `--autopilot` always uses automatic, and headless CLI remains automatic. HUD controls guide and XInput LB clutch mapping were updated; drive logs include `transmission=manual|automatic`.
- Validation: added full-manual DriveSession regression (clutch-held start, 1st-gear launch `31.05 km/h`/`2907 RPM`, rejected unclutched shift, Shift+E to 2nd with 0.08 s timer and clutch held, second gear `47.81 km/h`, Shift+Q down to 1st, zero retries). Installed posted-key UI checks: Shift+E -> gear 2 (`60.006` FPS, physics `1`, 0 underruns, 0 off-track); E then Q -> gear 1 (`60.000` FPS, physics `1`, 0 underruns); Shift+W clutch held -> RPM `8213`, speed ~0, `clutch=0`, gear 1 (`60.275` FPS, 0 underruns). Installed 45 s V8 oval autopilot: lap `25.46718 s`, `off_track=0`, physics `1.000x`, `60.028` FPS, 0 underruns/drains, no error. Four-camera smoke all exit 0/`ok=True`, 59.95-60.00 FPS, 0 starved blocks. CPU 2/2 and CUDA 4/4 pass; V8 zero-load trace `29BC1ACB...9940F2` unchanged.

## In-app engine selector (2026-12-18)

- Shared `enginePresets` catalog in `include/kinetra/config.hpp` (V8, INLINE-6, BOXER-6, INLINE-4, V8 SINGLE) now backs `engineConfigPath()` and both desktop UIs. The 3D drive app HUD has a clickable upper-left **ENGINE** selector with a checked popup menu plus `F1` cycling; selecting an engine restarts the worker/audio session, refreshes cached vehicle meshes/skid marks and HUD labels, and writes `engine_preset=` in the log. The engine test bench toolbar has an **Engine** checked preset menu that performs a full bench reset; custom `Open engine` files clear the checkmark.
- Validation: `validation.cpp` resolves all five catalog presets and rejects an unknown name. Posted-key UI checks reached `inline6` and `boxer6` with 60.0 FPS, 0 underruns/drains, 0 off-track and no error. Installed V8 45 s oval lap `25.46722 s`, `off_track=0`, physics `1.000x`, 0 underruns/drains, no error; 5 s four-camera smoke all exit 0/`ok=True`/0 underruns; bench capture exit 0 with 0 underruns and no error. CPU 2/2 and CUDA 4/4 pass; V8 zero-load trace `29BC1ACB...9940F2` unchanged. README, PROGRESS, VALIDATION and NEXT_STEPS updated.

## Selectable boxer-six engine (Porsche 911 GT3 RS-inspired, 2026-12-18)

- Added `configs/boxer6.json` (installed at `out/configs/boxer6.json`): 992 GT3 RS-inspired 3.996 L naturally aspirated boxer-six (102 mm bore, 81.5 mm stroke, 132 mm rods, 13.3:1 compression, 180-degree opposed banks, firing order 1-6-2-4-3-5, 900 RPM idle, 9000 RPM limiter, dual shared intake branches and two logical 3-cylinder exhaust groups). `--engine boxer6` is accepted by CLI, desktop drive and engine bench.
- Geometry/rendering/acoustics: opposed horizontal banks render with the existing ±90° bank rotation, HUD reads `BOXER-6` and bench header `4.0 BOXER-6`; `boxerSixLayout()` selects an equal-delay/equal-gain ±0.28 m merged-bank acoustic profile suppressing 3-cylinder half-order warble. V8 zero-load trace remains `29BC1ACB...9940F2`.
- Calibration/validation: 20 mm full-load sweep `367.9 kW` (`500.2 PS`) at 8336 RPM and peak torque `481.7 N m` at 4200 RPM; torque at 6300 RPM `441.3 N m`; 8500 RPM dyno hold `373.3 kW` / `419.4 N m` (-3.3% vs GT3 RS 386 kW / 525 PS). 10 mm mesh `368.8 kW` / `492.1 N m` (+0.25% power, +2.2% torque). 12 audio scenarios 0 clipped; full-load orders 3.0/6.0 dominant and half-order family `-41.3 dB` vs firing family `-13.6 dB`. Short-run tests cover horizontal banks/dimensions/even phases, mass-energy balance, both collectors, stereo audio and half-order merge.
- Verification: CPU 2/2 (`validation` 21.24 s, `engine_operations` 7.08 s); CUDA 4/4 (`validation` 21.29 s, `engine_operations` 7.15 s, `cuda_parity` 0.22 s, `cuda_engine_conservation` 8.98 s). Boxer6 four-camera autopilot smoke all exit 0/`ok=True`, 60.18-60.25 FPS, physics 0.99997-1.000×, `off_track=0`, 0 starved/drains, no error; bench capture exit 0, 61.51 FPS, 0 starved/drains, no error. V8 installed 45 s oval lap `25.4671 s`, 60.00 FPS, physics `0.999999×`, 0 starved/drains, no error. Boxer6 0-200 drag-strip replay: `12.065 s` / `398.0 m`, 4th gear 6891 RPM, 0 off-track, 0 clipped audio frames; demo `12_boxer6_acceleration_0-200_12.1s` M4A/WAV uploaded to FileBrowser.

## Startup exhaust gate: fix noisy start in all recordings (2026-12-18)

- Root cause of the "diarrhea" at the start of every recording (V8 and inline6): the exhaust auto-leveler amplified low-RPM starter cranking/pumping chatter to the same peak target as a running engine; raw exhaust frames were audible at full level from t=0 before the engine caught.
- Fix: `Acoustics` keeps a startup gate closed until RPM exceeds 750 continuously for 0.18 s, then latches and fades the exhaust in over 0.28 s (`runGate_` / `runHold_` in `audio.hpp`/`audio.cpp`). This avoids the inline-six cold-launch bog dip (827→470 RPM) opening the gate during low-RPM chatter. Warm/steady-state first states above 750 RPM open immediately. V8 and inline6 zero-load physics traces remain byte-identical; V8 audio intentionally changes to remove the same startup chatter.
- Regression test: `startupAudioGateTest()` in `validation.cpp` verifies initial 300 RPM cranking peak `< 1e-6` and nonzero running output after catch; startup start WAVs now begin near silence and fade in smoothly instead of starting at -17 dBFS chatter.
- All uploaded FileBrowser audio files (01–07, 10) and both V8/inline6 0–200 videos were regenerated/remuxed with gated audio; `Kinetra-ljudprov.zip` updated. Refinement: inline-six video v2 (`11_dragstrip_inline6_0-200_v2.mp4` / `11_inline6_acceleration_0-200_v2.m4a`) updates 09/10 and zip with the 750 RPM / 0.18 s stable gate; its start is silent (<-44 dBFS) through ~0.75 s then fades smoothly in while the engine is already climbing at 1200-1600 RPM. Verification: CPU 2/2 (`validation` 20.69 s, `engine_operations` 7.46 s); CUDA 4/4 (`validation` 20.65 s, `engine_operations` 7.33 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 9.02 s); V8 zero-load trace unchanged (`29BC1ACB...9940F2`); inline6 chase/engine desktop smoke exit 0, 60.35 FPS, physics 1.000×, 0 starved/drains, no error; V8 45 s oval lap 25.4470 s, 60.00 FPS, physics 0.999999×, 0 starved/drains, no error.

## Inline-six acoustic half-order fix (2026-12-18)

- Root cause of the "cow" warble: the V8-tuned `Acoustics` bank profile applied a 0.45 ms delay and 0.86 gain asymmetry (plus ±0.42 m spatial separation) to the two logical 3-cylinder inline-six exhaust groups. That prevented cancellation of the 1.5/4.5/7.5 crank-order half-orders: old inline6 full-load orders 3.0 -16.5, 6.0 -21.6, 4.5 -21.7, 7.5 -21.8 dB; half-order family -17.8 dB vs firing family -14.9 dB.
- Fix: `inlineEvenFireLayout(config)` selects an equal-delay/equal-gain, ±0.22 m source inline-six acoustic profile for `bankAngle == 0` six-cylinder engines in CLI, desktop drive, engine bench and tests; V8 default profile remains bit-identical (V8 full-load WAV hash `8A72A313...` and zero-load trace `29BC1ACB...9940F2` unchanged). New full-load orders: 3.0 -17.4, 6.0 -17.6, 9.0 -23.8; half-order family -39.1 dB (-21.3 dB), RMS -16.27 dBFS, peak -6.42 dBFS, 0 clipped. Synthetic validation regression enforces half-order ratio <5% and <25% of the V8-profile.
- Verification: CPU 2/2 (`validation` 20.94 s, `engine_operations` 7.19 s); CUDA 4/4 (`validation` 20.82 s, `engine_operations` 7.18 s, `cuda_parity` 0.22 s, `cuda_engine_conservation` 8.97 s). Inline6 desktop chase/engine 3 s runs exit 0, 60.30/60.33 FPS, physics 1.000×, 0 starved/drains, no error; V8 45 s oval lap `25.4670 s`, 60.00 FPS, physics `0.999997×`, 0 starved/drains, no error. Fixed inline6 0–200 video (`10_dragstrip_inline6_0-200_fixed.mp4`), updated prior `09` video and fixed M4A uploaded to FileBrowser with verified hashes.

## Selectable inline-six engine and dual exhaust groups (2026-12-18)

- Added `configs/inline6.json`: S54-inspired naturally aspirated 3.246 L inline-six (bore 87 mm, stroke 91 mm, rod 139 mm, compression 11.5, firing order 1-5-3-6-2-4, 850 RPM idle, 8100 RPM limiter, dual shared intake branches, two logical 3-cylinder exhaust groups). `--engine v8|v8-single-intake|inline4|inline6` selects presets in CLI, desktop drive and engine bench; `--config` remains supported and combining both is rejected.
- Inline geometry uses a continuous cylinder row when `bank_angle_deg == 0`, while the two logical banks retain twin collectors/tailpipes/resonators and stereo acoustic paths. 3D drive/bench rendering and HUD engine labels (`INLINE-6`) were updated; V8 zero-load trace remains byte-identical (`29BC1ACB...9940F2`).
- Calibration/validation: 20 mm full-load sweep peak `247.4 kW` (`331.7 hp`) at 7985 RPM and `372.3 N·m` peak (vs S54 reference 252 kW / 365 N·m); 10 mm mesh `247.9 kW` / `377.3 N·m` (+0.2% power, +1.3% torque). Short-run tests cover displacement/row/even firing, mass-energy conservation, both collectors active, stereo audio bounded/finite and no numerical fallback. All 12 audio scenarios recorded with 0 clipped frames (peaks -5.45 to -6.79 dBFS). CPU 2/2 (`validation` 20.64 s, `engine_operations` 7.12 s); CUDA 4/4 (`validation` 21.03 s, `engine_operations` 7.13 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 9.02 s). Inline6 four-camera smoke all exit 0/ok=True, 60.24-60.26 FPS, physics 0.9998-1.000×, 0 starved/drains, no error; V8 45 s oval lap `25.4670 s`, 60.00 FPS, physics 1.000×, 0 starved/drains, no error.

## Temporary tire-squeal mute and squeal-free 0–200 recording (2026-12-18)

- Added `inline constexpr bool tireSquealMixEnabled = false;` in `include/kinetra/audio.hpp`; `src/cli.cpp` and the desktop audio thread gate tire-squeal sample mixing behind it. The `TireAudio` synth and `tireAudioTest` remain intact for later retuning; engine/vehicle traces unchanged.
- Re-recorded 0–200 km/h with the installed CLI on the drag-strip preset: `13.275 s`, `637,200` audio frames, final `200.011 km/h`, 4th gear/6873 RPM, `off_track=0`, peak `0.4659087062`, RMS `0.1449433443`, `0` clipped. The 53-column trace is byte-identical to the old run (SHA-256 `47264A1D...7631`); old-vs-new WAV difference is confined to launch wheelspin `0.398–1.917 s` (RMS diff `0.006926`, peak `0.140442`). Uploaded `07_acceleration_0-200_13.3s_no_squeal.m4a` (269,215 bytes), its WAV and updated seven-file zip to FileBrowser share folder, verified by size/SHA-256.
- Verification: CPU 2/2 (`validation` 20.18 s, `engine_operations` 7.32 s); CUDA 4/4 (`validation` 19.96 s, `engine_operations` 7.14 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 8.87 s); CPU zero-load trace matches `captures/parity-old.csv` (`29BC1ACB...9940F2`). Installed desktop drag 3 s autopilot exit 0 (`simulated_s=3.128`, `off_track=0`, 60.33 FPS, physics 1.000×, 0 starved/drains, no error); installed 45 s oval autopilot exit 0 (`simulated_s=45.129`, lap `25.4469 s`, physics `0.999974×`, 60.00 FPS, 0 starved/drains, `skid_vertices=318`, no error).

## Drag-strip preset and 0–200 km/h recording (2026-12-18)

- Added `configs/r8-drag.json` (installed to `out/configs/r8-drag.json`): same R8-class vehicle/tire/suspension/driveline as the default preset with a flat 192-point drag-strip closed circuit (1500 m outbound straight heading +x from `(0,0)`, 14 m width, 12 m barrier run-off, 60 m-radius return bends, 120 m lane separation). Supports `--preset configs/r8-drag.json` in both CLI and desktop, including minimap/renderer track geometry.
- Measured with full-throttle replay: 25 s run reached `259.64 km/h` at `x=1214.82 m` (5th gear, `off_track=0`, `1.071×` headless RTF, 0 retries/first-order). Trace milestones: 0–100 `4.270 s` / `61.95 m`, 0–150 `7.855 s` / `188.11 m`, 0–200 **`13.275 s` / `454.34 m`** (200.011 km/h, 4th gear, 6873 RPM, `max |lateral|=0`, 0 off-track).
- 0–200 audio replay (2,655 frames) produced `637,200` WAV frames (`13.275 s`), peak `0.4659`, RMS `0.1451`, `0` clipped frames; M4A/AAC `44.1 kHz` stereo `160 kbit/s` `269,221` bytes. Uploaded `06_acceleration_0-200_13.3s.m4a`, `.wav` and updated six-file `Kinetra-ljudprov.zip` to FileBrowser share folder `Kinetra-ljudprov` (`https://filebrowser.grillkol.net/share/0XFQ_fFN/`), verified by size and SHA-256 download check.
- Verification after config/docs change: CPU 2/2 (`validation` 20.08 s, `engine_operations` 7.23 s); CUDA 4/4 (`validation` 20.08 s, `engine_operations` 7.04 s, `cuda_parity` 0.17 s, `cuda_engine_conservation` 8.84 s). Desktop drag preset 3 s autopilot exit 0, `simulated_s=3.147`, `off_track=0`, 60.36 FPS, physics 1.000×, 0 starved/drains, no error. Installed 45 s oval autopilot exit 0, `simulated_s=45.132`, lap `25.4670 s`, physics `0.999986×`, 59.99 FPS, 0 starved/drains, no error.

## Steering freedom, grass, skid marks and tire squeal (2026-12-18)

- Steering authority now uses nominal tire capability for the speed-sensitive wheel-angle limit, longitudinal reserve and yaw target; surface grip still limits tire force but grass/run-off no longer collapses wheel lock. Yaw trim limit 0.14 rad, smoothing 0.04 s, front-slip backoff bypassed with yaw-rate assist active; keyboard ramp 0.14 s build / 0.09 s return. Grass replay on a 1 m track went off-track at 3.025 s but yaw changed from 0° to 64.79° by 5.0 s at ~53 km/h with 15.99° steer angle.
- Skid marks: `Renderer` keeps a bounded persistent unlit/blended asphalt ribbon buffer (ring-capped ~18k vertices) driven by on-track wheel slip thresholds, follows road plane height, resets on teleport; log field `skid_vertices`. Posted-key W+A+Space handbrake run: exit 0, `skid_vertices=3426`, physics 1.000×, 60.02 FPS, 0 starved, no error; 45 s autopilot generated `skid_vertices=324`.
- Tire squeal: core `TireAudio` + `tireSquealExcitation` in `audio.hpp`/`audio.cpp`, procedural modulated 760–1350 Hz tones + stereo noise with 35/85 ms envelope, excitation from per-wheel slip ratio/angle and speed; integrated in desktop audio-thread `AudioPacket` ring and CLI `--drive --audio`. Unit test: sliding excitation 1, low-speed 0.0625, RMS 0.0482, peak 0.1948, normal slip silent, decays after slip. CLI 5 s grass replay `--audio`: 240,000 frames, combined peak 0.515, RMS 0.156, 0 clipped, RTF 1.129×. Desktop 45 s audio run: 0 starved/drains, no error.
- Verification: CPU 2/2 (`validation` 19.65 s, `engine_operations` 7.21 s); CUDA 4/4 (`validation` 19.93 s, `engine_operations` 7.29 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 9.48 s); CPU/CUDA zero-load parity byte-identical. Installed 45 s preset/ghost autopilot exit 0, 45.115 s, lap 25.4470 s, physics 1.000×, 59.96 FPS, render CPU 2.39 ms, HUD 0.276 ms, skid_vertices 324, 0 starved/drains, no error; installed four-camera smoke all exit 0/ok=True at 59.91–60.01 FPS, physics 0.9999–1.000×, 0 underruns.

## Forza-style steering/Ackermann, sport shifting and reverse gear (2026-12-18)

- `Vehicle` now implements Ackermann front-axle geometry with per-wheel `wheelSteerAngle`, and `DriveSession` adds a yaw-rate-target PI steering trim (`steeringYawRateAssist`, gains `0.12/0.25`, trim limit `0.10 rad`, anti-windup) plus telemetry `yawRateTarget`/`steeringTrim`; speed-sensitive feedforward and grip ceiling remain. Keyboard steering ramp is 0.30/0.18 s and smoothing default 0.06 s. Validation: Ackermann half-input angles 17.1595°/14.5607° (geometry residual 1.55e-15, mirror symmetric), cornering 1.119 g (97.3% µ), symmetry 1.08e-14; manual steer yaw target 0.5795 vs actual 0.6453 rad/s with +0.389° trim and 7.875° wheel angle; autopilot max offset 0.496 m, max lateral 11.084 m/s², advance 172.96 m, 0 off-track.
- Sport automatic shift defaults: `shiftTime=0.08 s`, upshift schedule 4800→7400 RPM by throttle (full throttle 7400), braking downshift threshold 3200 RPM with safe multi-gear candidate selection up to 6200 RPM, kickdown >0.65 throttle/<3500 RPM, downshift rev-match throttle blip during shift plus 0.14 s, upshift rev-cut 0.12 s; `sportShift=false` preserves comfort schedule. Launch 0.85 throttle upshift request 6950.4 RPM, 78.50 km/h in 2nd.
- Reverse: `DriverInput::reverse` selects gear -1 near standstill; desktop R = reverse, Backspace = reset (gamepad D-pad down reverse, Y reset), Q from 1st at rest also selects R and E from R selects 1st. Tests: gear -1, 33.26 km/h reverse (`vx=-9.24 m/s`, -5.27 m), braking stop, R→1 upshift and 30.50 km/h forward, high-speed reverse rejected; posted-key desktop R+W run exit 0 gear -1, 40.17 km/h, x=-108.9 m, no error. Replay format now 12 columns with legacy 11-column read compatibility; 2 s record/playback trace still SHA-256 identical.
- Verification: CPU 2/2 (`validation` 20.17 s, `engine_operations` 7.25 s); CUDA 4/4 (`validation` 19.81 s, `engine_operations` 7.32 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 8.89 s); CPU/CUDA zero-load parity byte-identical. Installed 45 s preset/ghost autopilot exit 0, 45.115 s, standing lap 25.4271 s, physics 0.999998×, 60.02 FPS, render CPU 2.18 ms, 0 starved/drains, no error; installed four-camera smoke all exit 0/ok=True, 59.96–60.07 FPS, physics 0.9999–1.000×, 0 underruns.

## Final verification and 120 s long run (2026-12-18)

- Installed CUDA release (`scripts/build.ps1 -Cuda -Install`): 45 s autopilot with preset/ghost exit 0, 45.126 simulated s, standing lap 26.0273 s, physics 1.000000×, 60.00 FPS, frame avg 16.667 ms, p99 22.21 ms, render CPU 2.26 ms, HUD 0.097 ms, 0 starved blocks, 0 drains, no error, ghost saved 59,916 bytes. 5 s ghost seed/overlay run exit 0, seeded best 26.0273206 s, 5.138 simulated s, 60.02 FPS, 0 starved. Four-camera installed smoke all exit 0/ok=True at 59.92–60.00 FPS, physics 0.9998–1.000×, 0 starved.
- 120 s long run: exit 0 in 120.2 s, 120.140 simulated s, 4 laps, flying best 23.9066 s (last 24.0268 s), 0 off-track/barrier, physics 0.999999×, 59.99 FPS, 1% low 49.38, p99 20.25 ms, render CPU 2.15 ms, HUD 0.118 ms, 7,183 frames, 0 starved/drains, no error. Working set 105.8→115.0 MiB then plateau 111.6–115.2 MiB; private 164.6→181.5 MiB then plateau 177.4–182.9 MiB; handles 432→430 (no monotonic leak). Ghost file updated to 23.9066 s (59,925 bytes).
- Final tests: CPU 2/2 (`validation` 15.91 s, `engine_operations` 6.82 s); CUDA 4/4 (`validation` 16.03 s, `engine_operations` 6.76 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.18 s); engine zero-load trace byte-identical CPU/CUDA. Remaining open items: physical XInput hardware, measured calibration/0–100 validation, human listening/feel, tire thermal/wear/pressure, gear-tooth contact, kerb physics/AI, and hot-reloading ghost overlay on a new best within the same run.

## HUD, minimap and ghost overlay polish checkpoint (2026-12-18)

- `src/drive_desktop.cpp` HUD additions: top-center 22-segment RPM/shift strip with large gear, RPM readout, blinking shift-up marker and `GHOST` badge; lower-left track map drawn from the active preset centerline with start marker and live car dot; sidebar HUD preserved.
- Ghost overlay: App loads `--ghost` file at startup and passes `LapGhost` to `Renderer::setGhost`; `buildGhost` interpolates x/y/yaw (shortest arc) by `telemetry.lapTime` and draws a translucent cyan exposed-frame ghost (floor, bulkheads, engine mass, rails, hoops, four wheels) using depth blending and no shadow pass; hidden after stored lap time.
- Renderer preset consistency: `Renderer` constructor now takes `VehicleConfig` from the active preset (wheel radius/CG/track width used by shadow and dynamic car parts) and shares `TrackConfig` with the session. Fixed previous default-only geometry assumption.
- Verification: 4 s chase capture with `--preset configs/r8-oval.json --ghost captures/ghost-test.csv --autopilot`: exit 0, simulated 4.118 s, seeded `best_lap_s=26.0275573`, physics 0.99972×, 60.26 FPS, frame avg 16.60 ms, p99 23.22 ms, render CPU 2.64 ms, geometry build 1.84 ms, HUD 0.26 ms, scene 0.11 ms, 0 starved audio blocks, no error, `captures/hud-ghost.bmp` produced. Four-camera smoke all exit 0/ok=True at 59.98–60.02 FPS, physics 0.9992–1.000×, 0 starved. CPU 2/2 (`validation` 15.91 s, `engine_operations` 6.82 s); CUDA 4/4 (`validation` 16.03 s, `engine_operations` 6.76 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.18 s); CPU/CUDA zero-load parity byte-identical.

## Extended CLI telemetry, replay and best-lap ghost checkpoint (2026-12-18)

- CLI drive trace extended to **53 columns** by appending actual steer angle, lateral acceleration, steering lateral limit, front slip angle, four wheel slip ratios and four lateral tire forces (original 41 columns preserved in front).
- Added `include/kinetra/replay.hpp` / `src/replay.cpp`: deterministic fixed-step input replay CSV (`kinetra_replay_v1`, 17-digit round-trip, contiguous timestamp/range/bool/header validation) and best-lap ghost trajectory CSV (`kinetra_ghost_v1`, 20 Hz samples, ordered/within-lap validation). `LapGhostRecorder` records the current lap and writes a new ghost only on a faster completed lap; `LapTimer::seedBestLap` + `DriveOptions::seededBestLap` carry best time across sessions/resets.
- CLI: `--record-replay FILE`, `--play-replay FILE` (requires drive, incompatible with autopilot/record), `--ghost FILE`; desktop: `--ghost FILE` (Worker loads/seeds and saves new best). `--play-replay` replays frames with exact `dt` and inputs and reproduces the original trace byte-for-bit.
- Evidence: 2 s autopilot recorded `400` frames, playback trace SHA-256 identical (`replay_trace_parity=True`); 53-column header/row verified. 32 s headless autopilot wrote ghost `lap_time_s=26.027557313080383`, `521` samples (`62,086` bytes), 0 off-track, `1.278×` RTF; subsequent 2 s run seeded `best_lap_s=26.02755731` with `laps=0`. Desktop 3 s `--preset configs/r8-oval.json --ghost ...` exit 0, physics `0.99955×`, seeded `best_lap_s=26.0275573`, 0 starved blocks, no error.
- Tests: CPU 2/2 (`validation` 16.07 s, `engine_operations` 6.63 s); CUDA 4/4 (`validation` 15.96 s, `engine_operations` 6.77 s, `cuda_parity` 0.18 s, `cuda_engine_conservation` 9.47 s); replay/ghost round-trip, malformed/out-of-range/unordered rejection and seeded lap tests added. Zero-load engine trace parity unchanged (byte-identical CPU/CUDA).

## Vehicle-dynamics calibration checks and regression tests (2026-12-18)

- Added validation coverage in `tests/validation.cpp`: front static weight share `0.4302` and quarter-car ride frequencies `2.106/1.990 Hz` range checks; steady cornering now requires lateral acceleration within `0.85..1.05 × µ g` (measured `1.123 g` = 97.7% of `1.15`) and checks left/right symmetry (`1.61e-14`); braking from 20 m/s stops in `20.27 m` (mean ~1.01 g) and requires finite distance in 3–30 m; 1 ms vs 0.25 ms cornering timestep convergence errors `2.23e-4` lateral / `2.54e-4` yaw; analytical downforce normal-load check (`661.51 N` at 30 m/s with `ClA=1.2`, error `6.21e-7`); `DriveOptions::vehicleStep=0` rejection.
- Calibration target/limitation table recorded in `VALIDATION.md`: layout/ride/braking plausible, grip is track-biased semi-slick (`1.15 µ`), aero/tire curves/suspension/driveline parameters remain provisional; 0–100 km/h calibration, tire thermal/wear and human feel/listening remain open.
- CPU tests 2/2 (`validation` 15.88 s, `engine_operations` 6.90 s); CUDA 4/4 (`validation` 15.78 s, `engine_operations` 6.81 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.19 s); CPU/CUDA zero-load engine trace byte-identical.

## Declarative drive presets checkpoint (2026-12-18)

- Added `include/kinetra/presets.hpp` / `src/presets.cpp`: dependency-free JSON parser, partial overrides, explicit errors and validation for `DrivePreset` (`vehicle`, `tire`, `suspension`, `driveline`, `track`; six gear ratios; `awd`/`rwd`/`fwd` layouts; optional explicit `centerline` rows `[x_m,y_m,z_m,banking_rad]` or objects; omitted centerline keeps the procedural oval). `configs/r8-oval.json` is the generated full default preset (140 centerline points).
- CLI: `--preset FILE` for `--drive`/`--autopilot`, `--write-preset FILE` to export defaults or an edited preset; help updated. Desktop: `--preset FILE` loads the shared `DrivePreset` into both the `DriveSession` and the renderer/track geometry so custom centerlines/banking/width match physics and drawing.
- Validation: default JSON round-trip, partial overrides (RWD, custom centerline, tire/ARB/gears/width), on-disk `configs/r8-oval.json`, and malformed/unknown-key/wrong-type/range/gear-count/zero-track rejection tests added. Default vs `--preset configs/r8-oval.json` 2 s drive traces are byte-identical (`preset_trace_parity=True`). CPU tests 2/2 (`validation` 15.93 s, `engine_operations` 6.72 s); engine zero-load parity unchanged.

## Realtime margin, multirate vehicle and async audio checkpoint (2026-12-17)

- **Engine hot-path cleanup preserving byte-identical zero-load parity:** exact in-range shortcut in `wrap()` (saves 32 `fmod` reductions per engine stage), cached cylinder phases between coupling/thermo passes, and `DriveOptions::engineProfiling` (default false; `kinetra_cli --drive --profile` enables detailed engine phase timers). `DriveSession` no longer forces per-step `Clock::now` profiling.
- **Multirate vehicle coupling:** new `DriveOptions::vehicleStep` (default `0.00005 s`, 20 kHz, validated `1/30000..0.005 s`). Engine/CFD adaptive steps remain ~86 kHz in drive mode; wheel drive torque/reflected inertia are interval-averaged and `Vehicle::step` runs at 20 kHz. Fidelity vs single-rate 86 kHz: launch 76.10 vs 77.27 km/h (-1.5%), manual steer yaw 0.4623 vs 0.4597 rad, braking min RPM 798.3 vs 808.8 (threshold >780), 45 s lap 26.0276 vs 26.1878 s (+0.6%), max lateral 2.50 m, 0 off-track.
- **Desktop async audio:** `src/drive_desktop.cpp` adds `EngineStateRing` (8192-entry lock-free SPSC queue); physics thread pushes engine states, a dedicated audio thread runs `Acoustics::update` and feeds `AudioQueue`, preserving exact state order and removing ~6% synthesis work from the physics critical path.
- **Measured headless 45 s autopilot (10 threads):** 45 s in 34.90 s wall = **1.289× real-time** (previous ~1.106×), lap 26.0276 s, 0 off-track, 4,011,280 steps, 0 retries/0 first-order. Headless `--audio` 2 s: `real_time_factor=1.216`, `audio_s=0.118`, 96,000 frames, peak 0.461, 0 clips.
- **Desktop 12 s autopilot (release build):** simulated 12.12 s, physics `0.99999×`, 59.98 FPS, p99 22.03 ms, render CPU 2.33 ms, audio latency 251.5 ms, 0 starved blocks, 0 drains, no error. CPU tests 2/2, CUDA tests 4/4, CPU/CUDA zero-load trace byte-identical.

## Cornering balance / understeer fix (2026-12-17)

- Driver feedback: severe understeer, maximum corner ~50 km/h (~0.44 g in the 45 m-radius bends). Root causes were the conservative steering assist (7 m/s² cap, 0.72 grip margin, bicycle angle without tire-slip compensation, front-slip backoff starting at 75% peak), front-biased anti-roll (12/9 kN/m), front-weighted ESC braking and an autopilot corner target of only 4.2 m/s².
- Changes: `steeringAssistLimit=12.0 m/s²`, `steeringGripMargin=0.92`, new `steeringUndersteerGradient=0.0020 rad/(m/s²)` compensating tire slip in the steering-angle mapping; front-slip backoff moved to 95% of peak with 0.75 floor; ARB changed to front 8,000 / rear 13,000 N/m for a roll-stiffness share near the 43% front weight share; ESC max torque 3,500 N·m and rear-biased 85/15 using the effective understeer wheelbase; new telemetry/HUD/log fields for actual steer angle, lateral acceleration, steering lateral limit and max front slip angle; autopilot maps pure-pursuit curvature directly to desired lateral acceleration relative to the current lateral limit and corners at 9.2 m/s². Validation autopilot now requires peak lateral acceleration > 9.0 m/s².
- Measured: validation autopilot peak lateral `11.36 m/s²` at `73.84 km/h`, final `74.61 km/h`, max track offset `2.25 m`, no off-track. Headless 45 s lap `26.1878 s` (was 34.2904 s), final `74.11 km/h`, right/left bend averages `74.5`/`74.7 km/h` (max entry `86.2 km/h`), max lateral offset `3.33`/`3.81 m`, `off_track=0`, `barrier_contact=0`. Installed desktop 45 s capture: `45.144` simulated s, lap `26.0076 s`, final `73.45 km/h`, `lateral_m_s2=8.69`, `lateral_limit_m_s2=9.43`, `steer_angle_deg=4.41`, `front_slip_deg=2.52`, physics `0.999985×`, 59.99 FPS, 1% low 54.48 FPS, p99 `18.36 ms`, render CPU `2.37 ms`, 0 starved blocks, 0 drains, no error. Physical steady limit for the provisional µ≈1.15 on a 45 m radius is ~81 km/h, so the car now corners near its tire limit rather than an artificial assist cap.
- Tests: CPU 2/2 (`validation` 18.34 s, `engine_operations` 7.77 s); CUDA 4/4 (`validation` 18.33 s, `engine_operations` 7.27 s, `cuda_parity` 0.23 s, `cuda_engine_conservation` 10.88 s); engine zero-load trace byte-identical (`3,305,464` bytes, SHA-256 match).

## Driver-feel, idle/audio and rendering fixes (2026-12-17) — steering-margin/ARB values superseded above

- Physics/controls: `DriveOptions` gains `steeringGripMargin` (0.72 at that checkpoint; revised to 0.92 above), `stabilityAssist` and `autoHold`, plus `idleAssist`; `Engine::Control::idleGovernor` is a drive-only opt-in that stabilizes idle (~940–950 RPM, ~0.1% ripple) while keeping default/zero-load engine traces byte-identical. `Vehicle` gains per-wheel `escBrakeTorque` and `applyStandstillHold`. `DriveSession` adds grip-aware steering limiting (tire load/surface grip/friction reserve/front-slip backoff), yaw-error ESC brake vectoring, auto-hold, earlier/faster braking declutching, declutched downshifts and a bounded rev-match cut timer so low-throttle downshifts cannot deadlock launch.
- Desktop input: keyboard steering corrected (`A/Left` = +1 left, `D/Right` = -1 right) with 0.40 s ramp-in / 0.22 s return; HUD steer bar mirrored accordingly; XInput mapping unchanged (negative stick X = left). Cameras renamed/labels CHASE, FRONT (legacy CLI alias `cockpit`), ORBIT, ENGINE; `C` cutaway removed and `--cutaway` accepted as no-op.
- Presentation: closed car body/interior removed by request; `src/drive_desktop.cpp` now draws an exposed drivetrain-focused scene (tubular frame, engine internals, curved exhaust/mufflers/tips, intake, flywheel/clutch, gears, propshaft, differentials, CV halfshafts, double-wishbone suspension, coilovers, steering, twin-spoke wheels/rims, discs/calipers). Renderer upgraded to PBR-style GGX/environment/fresnel shader with filmic tone mapping + sRGB, 2048² PCF shadow map, 1.5× supersampled scene FBO, GDI Segoe UI font atlas HUD, darker technical proving-ground palette, barrier walls and fixed checkered start gantry. Static chassis/exhaust/casing and wheel/caliper meshes are cached; allocation-free cylinder generation reduces dynamic build to ~1.3–1.9 ms.
- Pacing/diagnostics: persistent 16.67 ms schedule with `timeBeginPeriod(1)`, 80 Hz snapshot dead-reckoning extrapolation to render time, frame log/HUD stats (avg/p99/max frame ms, 1% low FPS, render CPU ms, build/shadow/scene/HUD profile, vsync, x/y/yaw, auto-hold/ESC/barrier).
- Verification: CPU 2/2 (validation 17.87 s, engine_operations 7.41 s) and CUDA 4/4 (validation 18.20 s, engine_operations 8.35 s, cuda_parity 0.30 s, cuda_engine_conservation 12.59 s); engine zero-load parity byte-identical (`3,305,464` bytes). Final installed 45 s 3D autopilot: 45.14 simulated s, lap 34.2904 s, physics 1.000×, 59.98 FPS avg, render CPU 2.12 ms, 0 starved audio blocks, 0 drains, stayed on track (1% low 45.6 FPS because documentation commands overlapped the host during capture; clean 6 s run p99 18.13 ms). 6 s run: 60.00 FPS, p99 18.13 ms, physics 0.9994×. Four-camera smoke (`scripts/drive3d_smoke.ps1`, cameras chase/front/orbit/engine): all ~60 FPS, 0 starved. Posted-key checks: idle exact hold (`x=-70,y=-45`, speed~0, auto_hold=1); D gives steer=-1/yaw -40.35° (right); A gives steer=+1/yaw +40.0° (left), all 0 starved. Manual braking minimum RPM 808.8 > 780 threshold, final speed ~1.6e-11 km/h, auto-hold drift 0; drive idle drift 0.
- Remaining: physical XInput gamepad test, human listening of idle after governor change, measured parameter calibration, tire thermal/wear, gear-tooth contact, long-session drive memory profile.

## Complete 3D car simulator baseline (2026-12-17) — superseded presentation details

- Physics core upgrade (`5521121`): `include/kinetra/math.hpp`; `TireConfig` camber thrust/grip loss; `Vehicle` rewritten as 14-DOF 3D model (6-DOF quaternion chassis, four unsprung wheel vertical DOFs, four wheel-spin DOFs, spring/damper/bump-stop/anti-roll suspension, kinematic camber/bump steer, aero, per-wheel drive/brake API and local surface plane contact); `Driveline::coupleWheels` AWD/RWD/FWD with centre/front/rear LSD and per-wheel torque/reflected inertia; `Track` 3D elevation/banking/surface queries; `DriveSession` surface-plane integration, per-wheel telemetry, 40-column CLI drive trace; tests for equilibrium, heave, camber, AWD/LSD split/transfer/caps, banked 3D surface, elevated session start and existing drive regressions.
- OpenGL 3D app (working tree/current checkpoint): `src/drive_desktop.cpp` replaces the GDI top-down app. Uses OpenGL 3.3 core (tested OpenGL 4.6 NVIDIA RTX 3060 Ti), procedural oval/ground/trees/start gantry, procedural car body/interior, animated engine internals from real engine state (crank, rods, pistons, camshafts, valve lift), transaxle gears, propshaft, differentials, spinning halfshafts, double-wishbone suspension, coilovers, steering links, wheels/rims/brake discs/calipers, cutaway transparency, chase/hood/orbit/engine-cutaway cameras, 5×7 bitmap HUD with wheel loads/suspension/roll/pitch/drive split, keyboard/mouse and dynamic XInput gamepad support, shared `AudioQueue`/`WavePlayer` live exhaust audio with 120 ms simulation lead, `--autopilot --camera chase|cockpit|orbit|engine --cutaway --capture --log` smoke mode. Paced 16.67 ms PeekMessage/render loop (with `timeBeginPeriod(1)`) replaced timer rendering, raising FPS from ~42 to ~60.
- Added `scripts/drive3d_smoke.ps1` to run all four camera smoke captures and validate logs.
- Verification: CPU 2/2 tests (validation 14.96 s, engine_operations 7.09 s), CUDA 4/4 tests (validation 14.88 s, engine_operations 7.08 s, cuda_parity 0.20 s, cuda_engine_conservation 9.75 s); CLI zero-load trace byte-identical (`3,305,464` bytes); headless 4 s drive audio 191,999 frames, peak 0.461, 0 clipping, 1.017× RTF; final installed 42 s 3D autopilot capture completed a 34.2706 s lap at 1.000× physics pacing, 61.4 FPS, 0 starved audio blocks, 0 queue drains; posted-key manual throttle reached 108.9 km/h in 3rd gear and steering left the track with off-track state, physics 0.990×, 60.9 FPS, 0 starved blocks; four-camera smoke 60.8–62.6 FPS, physics 0.988–0.997×, 0 starved blocks. Screenshots in ignored `captures/drive3d-*.bmp/png` (chase, hood/cockpit, orbit, engine cutaway, lap).
- Barrier handling added: track run-off barrier limits (`barrierRunoff`, `beyondBarrier`, `barrierLimit`), `Vehicle::applyBarrierImpulse` (inward penetration correction, restitution/friction impulse, validation), `DriveSession` integration/telemetry/CLI trace `barrier_contact`, and unit tests (y -0.25 m, vy -1.5 m/s, vx 4.0 m/s).
- Known gaps: provisional uncalibrated vehicle/tire/suspension/driveline/track parameters; physical XInput gamepad untested; no tire thermal/wear, gear-tooth contact or long-session drive memory profile; oval is flat by default though 3D elevation/banking is supported and tested.

## Playable drive baseline (2026-12-17) — GDI precursor superseded by the 3D app

- New/changed files: `include/kinetra/drive_session.hpp`, `src/drive_session.cpp` (Engine+Driveline+Vehicle+Track session, automatic starter/clutch/shift, TC/ABS, steering assist, reset, telemetry, lap timing, pure-pursuit autopilot); `include/kinetra/vehicle.hpp`/`src/vehicle.cpp` (per-step `surfaceGrip` for off-track grip); `src/drive_desktop.cpp` + `kinetra_drive` CMake target (top-down Win32/GDI drive app); `src/cli.cpp` (`--drive`, `--autopilot`, drive trace + audio/WAV path); `tests/validation.cpp` (`driveSession` regression); docs.
- Defaults are provisional R8-class RWD estimates and a procedural 14 m-wide oval (45 m corner radius, ±70 m straights, ~563 m lap); the vehicle uses the open-differential rear-axle split. Automatic clutch and automatic shift are on by default; `DriveOptions::automaticShift=false` allows sequential manual shifting. Set `threads`/`cuda` through `DriveOptions`.
- Controls in `kinetra_drive.exe`: W/Up throttle, S/Down brake, A/D or Left/Right steer, Space handbrake, E/Shift up, Q/Ctrl down, R reset, Esc quit, mouse wheel zoom. HUD: speed, RPM/gear/shift, throttle/brake/clutch/steer bars, lap/best/last, track-limit/wrong-way/stalled/engine-running notices, FPS, physics pacing and audio queue/starved count. `--autopilot --capture file.bmp --log file.txt --seconds N`, `--threads N`, `--ir FILE.wav`, `--source runner|tailpipe`, `--cuda` are supported.
- Desktop worker runs `DriveSession::advance` in <=6 ms chunks against wall time + 120 ms simulation lead, pushes generated frames into the 16,384-frame `AudioQueue` feeding the 256-frame/6-buffer `WavePlayer`, and publishes snapshots at ~80 Hz. The window primes the ring before opening the WaveOut device; this removed the initial ~30-block startup starvation seen with the earlier unprimed start.
- Verified: CPU 2/2 and CUDA 4/4 tests pass; zero-load `start` trace byte-identical (`3,305,464` bytes, SHA-256 `29BC1ACB...D9940F2`); headless 3 s `--drive --autopilot --audio` produced 143,999 frames, peak 0.461, 0 clipping, 1.055× RTF; 45 s desktop autopilot completed one lap in `34.6506 s` at 1.00× physics pacing, 62 FPS, zero starved blocks/drains; posted-key manual throttle reached 108.8 km/h in 3rd gear and manual steering left the track with the low-grip state, both with zero starved audio blocks. See `VALIDATION.md#playable-drive-baseline` for details.
- Remaining drive work: human feel/listening evaluation, JSON vehicle/track/driveline presets, recorded replay files, measured parameter calibration, AWD/LSD, chase/cockpit cameras, gamepad support, suspension/elevation/kerbs, tire/road audio and ghost/AI. The engine full-load throughput deficit (about 0.87× on four workers) still can starve audio in heavier driving conditions; the drive baseline measured 1.00× on 10 threads during the autopilot lap and manual smoke runs, but this is not a guarantee across machines.

## Driveline Phases 1-3 core (2026-12-17)

- Phase 1 (`e49ae82`): `Driveline` clutch/gearbox/final-drive/energy core and engine crank load port; unit and engine-port tests; CLI zero-load trace parity.
- Phase 2 (`cea7781`): `include/kinetra/tire.hpp`/`src/tire.cpp` combined-slip tire with load sensitivity and rolling resistance; `include/kinetra/vehicle.hpp`/`src/vehicle.cpp` planar 3-DOF four-wheel chassis, quasi-static weight transfer, aero, four-wheel brakes/static hold and RWD axle load API. Tests: tire peak fraction 1.000, straight acceleration 7.34 m/s after 2 s with zero lateral drift, braking final speed 0.28 m/s after 5 s, left steer yaw rate +0.59 rad/s and lateral acceleration 10.3 m/s^2.
- Phase 3 core (`cea7781`): `include/kinetra/track.hpp`/`src/track.cpp` closed centerline arc-length sampling, projection/lateral distance, grip limits and `LapTimer` start/finish/wrong-way logic, tested with a 100 m-radius synthetic circle; Phase 3 integration completed in the playable drive baseline above.

## Driveline Phase 1 (2026-12-17)

- Added `include/kinetra/driveline.hpp` and `src/driveline.cpp`: provisional configurable gear ratios/final drive/efficiency/clutch capacity/gearbox inertia/brake capacity, signed ratio mapping (reverse/neutral/forward), sliding/locked clutch coupling with exact next-step synchronisation when within capacity, slip power and gear loss accounting, and reflected gearbox inertia. Defaults are explicitly provisional.
- Added `Control::drivelineTorque` (signed N m, positive assists crank rotation) and `EngineState::starterTorque` / `drivelineTorque`; engine validates finite load and includes it in crank integration. With zero load the CLI `start` trace is byte-identical to `captures/parity-old.csv`.
- Added `driveline` validation tests: config/gear validation, ratio mapping, locked acceleration and reflected inertia, slipping launch with work/kinetic/slip/gear-loss residual fraction `2.10e-5`, reverse/neutral/brake/disengaged outputs, and an actual Engine load-port acceleration check (`+2.64 rad/s` over 0.02 s with 50 N m). CPU tests 2/2 pass; CUDA build tests 4/4 pass; build includes `src/driveline.cpp`.
- Added `DRIVELINE_PLAN.md` with accepted Phase 0/1 status and future tire/chassis/track/desktop phases. No vehicle/tire/track or desktop drive UI yet; next is Phase 2 (four-wheel tires, planar chassis, load transfer, JSON vehicle config). Recommended provisional defaults remain RWD first, automatic-clutch sequential shifting and flat 2D tracks, subject to user confirmation.

## Exhaust acoustic chain upgrade (2026-12-17)

Changed files on top of `65d9885`: `include/kinetra/audio.hpp`, `include/kinetra/engine.hpp`, `include/kinetra/pipe.hpp`, `src/audio.cpp`, `src/cli.cpp`, `src/desktop.cpp`, `src/desktop_runtime.cpp`, `src/desktop_runtime.hpp`, `src/engine.cpp`, `tests/validation.cpp`, plus documentation. Physics code changes are limited to publishing per-cylinder runner acoustic state (`exhaustRunnerPressure`, `exhaustRunnerDynamic`, `cylinderBank`, `cylinderCount`, runner/tail lengths) from the accepted staged CFD port and exposing `Pipe::stagedAt`; the CLI trace against the saved opt1 baseline is byte-identical.

What changed acoustically:

- `EngineState`/`Engine::stage` expose per-cylinder exhaust runner gauge pressure and dynamic pressure from the staged CFD state. `stagedPort` supports the CPU staged pipe and CUDA staged report.
- Exhaust default source is now per-cylinder runner pressure/dynamic using the Engine Simulator form `attenuation^3 * 1600 * ((p - p_atm) + 0.1 * dynamic)`, scaled by `1 / (cylinderCount * (runnerLength + tailLength)^2)`. Tailpipe boundary-flow differentiation remains available with `--source tailpipe`.
- Exhaust conditioning: 47-tap 2x anti-alias FIR/decimation (existing signal path), 1900 Hz fourth-order Butterworth input low-pass, 10-sample jitter filter (10 kHz fourth-order noise filter, scale 0.6), 10 Hz DC blocker, 1% derivative / 99% air-noise mix with 2000 Hz fourth-order multiplicative noise, zero-latency partitioned FFT convolver (block 128 at 48 kHz, 256 at 96 kHz), calibrated deterministic 0.18 s procedural modal IR (23 damped modes 88-11,500 Hz plus early burst), runtime WAV IR loader with resampling/trimming/validation/normalization, post-leveler order-tracking notches at 0.5 and 1.0 shaft orders (complex 2 Hz baseband low-pass), bank path asymmetry 0.45 ms / 0.86 gain, 0.45x-rate fourth-order output low-pass, peak leveler (target 0.30, clamp 1e-9..8), soft limiter.
- Added `--ir FILE.wav` and `--source runner|tailpipe` to CLI and desktop; `Bench` accepts IR path and exhaust source. Runtime IR assets remain external and out of Git.
- Added `audioChain` validation test covering partitioned convolution against direct convolution (1.49e-7 relative max error), procedural determinism, IR load/restore/rejection (including 44.1 kHz resampling), 48/96 kHz output, and runner/tailpipe source selection.

Measured results on this host:

- CPU build 2/2 tests pass (`validation` ~0.6-0.7 s, `engine_operations` ~7.5-9.5 s). CUDA build (arch 86) 4/4 tests pass (`cuda_parity` 0.24 s, `cuda_engine_conservation` 11.85 s).
- CLI trace parity versus the saved opt1 baseline: byte-identical `3,305,464`-byte CSV for `--scenario start --seconds 2 --threads 4`.
- New default procedural IR at 4,000 RPM (`--pedal 0.55`, window 5.75-7.75 s) against GM LS reference raw capture: mean RPM +0.14, mean brake +2.48 N m; level-matched bands: 80-250 Hz -2.0 dB, 250-1,000 Hz +0.2 dB, 1-4 kHz -1.3 dB, 4-10 kHz +0.6 dB, 10-20 kHz +1.0 dB (20-80 Hz metric +5.9 dB is contaminated by finite-window leakage from the strong 100 Hz 1.5-order line; 0.5/1.0 order lines are -9.5/+2.2 dB relative to reference); crest 7.16 dB vs 6.75 dB; cycle CV 0.0073 vs 0.0068; no clipped frames.
- At 2,500 RPM (`--pedal 0.18`, window 5.75-7.75 s): mean RPM +0.08, mean brake +1.41 N m; bands 80-250 -0.4, 250-1,000 +0.2, 1-4 kHz +6.3, 4-10 kHz -0.6, 10-20 +0.2 dB; 6.5 order -5.8 dB below reference and 8.0 order +8.8 dB. The 1-4 kHz low-RPM brightness is the main known tonal residual.
- Audio CPU cost at held 4,000/2,500 RPM is about 0.066 s per simulated second (`audio_s` 0.53 s for 8 simulated s), with no per-update heap allocations; new order notches and FIR/convolution add only a small share of the engine load.

Known open audio items: no human listening evaluation yet; 2,500 RPM 1-4 kHz brightness and weak 6.5 order; the 12-scenario PCM/48-96 kHz residual matrices in `AUDIO_QUALITY.md` predate the new chain and still need regeneration; physical Audi 4.2 recording/IR calibration and wired loopback remain unavailable. External Engine Simulator IR files under ignored `build/` are only for local A/B testing and must not be committed.

The existing numerical physics, CUDA parity, throughput and latency results in `VALIDATION.md`, `BENCHMARKS.md` and `AUDIO_QUALITY.md` remain applicable unless a section says it was measured on the previous acoustic chain.

## Measured playback latency (target host, final build)

Command: `out/kinetra_latency.exe --block N --queue Q --trials 12`. Default output was WaveOut device 0 (`SteelSeries Sonar - Gaming`), WASAPI render loopback at 96 kHz, 8 channels; playback 48 kHz stereo. Latency runs from ring insertion to the loopback point and includes ring frames ahead of the marker plus device buffers. Raw logs are in ignored `captures/audio-latency/final/`.

| Block | Buffers | Ring | Detected | Median ms (min–max) | Starved blocks | Queue drains |
|---:|---:|---:|---:|---:|---:|---:|
| 256 | 6 | 1,920 | 12/12 | 62.0 (53.3–67.2) | 0 | 0 |
| 512 | 3 | 960 | 11/12 | 38.9 (31.2–54.5) | 300 | 0 |
| 512 | 3 | 1,920 | 12/12 | 63.2 (56.7–77.6) | 0 | 0 |
| 512 | 3 | 2,880 | 12/12 | 85.8 (75.4–95.9) | 0 | 0 |
| 1024 | 3 | 1,920 | 12/12 | 88.7 (80.5–106.8) | 0 | 0 |

The tool reproduces the earlier captures (512/1920 was 58.9 ms median on 12/14). Correlation was 1.000 on most trials; only the starved 960-frame ring had lower correlations and one missed marker. `--input` (wired/acoustic loopback) has **not** been exercised with a real loopback; only the render-loopback path is verified.

## Throughput finding (important)

Audio frames follow simulated time (`Acoustics::update` and `Bench::run`), while the WaveOut device consumes at 48 kHz real time. Therefore `Bench::run` starves the playback ring whenever steady-state simulated throughput is below 1.0×. This was previously masked in the reported 60 s capture (single-inlet preset, 59.85 simulated s in 60 s, zero software underruns).

With the installed CUDA-enabled release, constant gas properties and four CPU workers:

| Workload | Result |
|---|---|
| Headless CLI full load, twin-inlet reference (400 cells), 8 s, no trace/WAV | 3 runs: 8.85 / 8.99 / 8.85 s wall = 0.890–0.904×; ~10.44 µs mean step; 0 retries / 0 first-order |
| Headless CLI full load, single-inlet preset (378 cells), 8 s, no trace/WAV | 3 runs: 8.32 / 8.43 / 8.22 s wall = 0.949–0.973×; ~10.46 µs mean step |
| Headless CLI full load, twin, WAV only | 8.33 s = 0.961× |
| Headless CLI full load, twin, WAV + CSV trace | 9.52 s = 0.840× |
| Desktop full load, 4 workers, 30 s | 26.337 simulated s, 1,957 starved blocks of 256 frames |
| Desktop full load, 4 workers, 60 s | 52.606 simulated s in 60.35 s = 0.872×; 4,065 starved blocks; 0 device queue drains |
| Desktop full load, 4 workers, 120 s | 105.376 simulated s in 120.71 s = 0.873×; 7,913 starved blocks; 0 device queue drains |
| Desktop warm start/idle, 30 s | 30.021 simulated s in 31.27 s = 0.960× including startup; 0 starved blocks; 854 RPM |

Rendering stayed around 56–64 FPS in every desktop run, which is why FPS must not be used as a throughput metric. The desktop profile for the 120 s run shows 77.36 s CFD, 22.61 s coupling and 10.35 s thermodynamics, about 92% of wall time inside the engine worker. Session variance in the 8 s CLI runs is several percent (WAV/trace output and background load move individual runs), so use the 60/120 s steady desktop numbers as the reliable figure: ~0.87×. The twin-inlet topology costs roughly 5–6% over the single-inlet preset, mostly the extra 22 cells; there is no evidence of a twin-specific computational bug.

Memory sampling every 3 s (PowerShell `PrivateMemorySize64`, `WorkingSet64`, `HandleCount`):

- 60 s run: private 136.4–136.6 MiB, working set 73.7–74.0 MiB, handles 402–404.
- 120 s run: working set 74.5–77.9 MiB, handles 410–442, private stayed 137.4 MiB until ~27 s, stepped once to ~425 MiB, then 390 MiB at 102 s with no further growth. The previous session's 120 s capture (`captures/audio-latency/cpu-long-memory.csv`, older binary) was flat near 202 MiB. Cause of the one-time step is unknown; repeat with heap/ETW tooling if it matters.

Sanity check: `out/kinetra_bench.exe --cells 1000 --steps 96` measured 30.36 M CPU cell updates/s (0.546× real-time factor on that isolated fixed-18µs workload), versus 24.38 M in the stored 256-step sweep; treat as normal session variance.

## Known issues and open work

1. **M9 performance target not met.** Twin-inlet full-load throughput is about 0.87× on the desktop and the 2× headroom target is far away. Highest-value next step: identify a reproducible steady-hold microbenchmark, then optimise the CFD loop (about 65% of wall) and coupling (about 20%). SoA storage, reducing per-pipe boundary overhead on short pipes, or conservative multi-rate coupling are candidates. Preserve scalar parity and validated tolerances.
2. **Audio underruns at full load.** Consequence of (1). Do not hide it with time-stretching or by dropping physics; either get throughput above 1.0× or explicitly document any fallback.
3. **CUDA coupled path too slow** for real-time audio at this engine size (small networks pay per-step WDDM sync). Isolated graph-batched pipe benchmark is fast and matches CPU. Compute Sanitizer fails to initialise the WDDM debugger interface on this host, so GPU sync/leak verification remains open.
4. **M6 acceptance still missing:** physical Audi 4.2 recording with synchronized RPM/torque and documented microphone geometry, human listening evaluation of the matched Engine Simulator pairs, and a real wired/acoustic loopback measurement. `kinetra_latency --input` is untested.
5. **M7 calibration:** constant-property reference produces ~289 kW vs Audi's 309 kW at rated speed (about −6%); the temperature-dependent option produces ~213 kW and needs separate calibration. Twin-shared vs split intake results are documented; inter-bank acoustic communication in the real intake is unverified.
6. **Renderer portability:** desktop is Win32/WGL only (OpenGL 4.6, MSAA, PBR, shadow map). Non-Windows builds are core/CLI only.
7. **Non-obvious code paths to know before editing:**
   - `Bench::run` (`src/desktop_runtime.cpp`) drives simulation target time from wall time (`target=min(engine.time+0.046,target+wall+lead)`), caps the ring at 2000 frames while producing, and fills `idleRingFrames` (40 ms) of silence/tone when not producing. Changing `playbackBufferCount` or the ring cap changes measured latency and starvation behaviour.
   - `src/win_audio_latency.cpp` resolves endpoint IDs with `DRV_QUERYFUNCTIONINSTANCEID` on the WaveOut ID and requires `winrt` SDK headers (hence the `scripts/build.ps1` INCLUDE change). `endpointId` is used for both render and input endpoints.
   - `docs` and code comments are the authority for tolerances; `captures/` and `out/` are git-ignored and not committed.

## Remaining task order (suggested)

1. Drive refinements: add JSON vehicle/track/driveline presets, recorded replay files, calibration/tuning of the provisional RWD parameters, AWD/LSD, chase/cockpit cameras, gamepad support and optional tire/road audio. Re-run `kinetra_drive.exe --autopilot --seconds 45 --log ... --capture ...` after changes.
2. Investigate and reduce twin-inlet full-load cost; target ≥1.0× first, then 2× headroom. Re-run `scripts/benchmark.ps1 -Cuda`, `scripts/mesh_study.py`, and the 60/120 s desktop captures to confirm no numerical regression.
3. Add a physical loopback run for `kinetra_latency --input` and record the result in `AUDIO_QUALITY.md`.
4. Wired/acoustic latency, long-session heap check, CUDA sanitizer when a working debugger interface is available.
5. Calibration work (M7): high-speed breathing, combustion and heat transfer; thermal-property calibration across idle/part/full load; measured R8 data if obtainable.
6. Final M9 review and reports.

## Useful commands

```powershell
# Build and test (toolchain not on PATH here)
./scripts/build.ps1 -Cuda -Test -Install -ToolchainRoot '../Fluid Sim 3D/.tools'

# Latency matrix (needs an audio output endpoint)
./out/kinetra_latency.exe --devices
./out/kinetra_latency.exe --block 512 --queue 1920 --trials 12

# Headless throughput comparison
./out/kinetra_cli.exe --scenario full-load --threads 4 --seconds 8
./out/kinetra_cli.exe --config configs/v8-single-intake.json --scenario full-load --threads 4 --seconds 8

# Desktop capture (replace 120 with duration; --threads 4 default is 4 but pass explicitly)
./out/kinetra.exe --capture captures/x.bmp --log captures/x.txt --seconds 120 --threads 4 --scenario full-load

# 3D drive mode (interactive, or scripted smoke captures)
./out/kinetra_drive.exe --config configs/v8.json
./scripts/drive3d_smoke.ps1 -Exe out/kinetra_drive.exe -Seconds 5 -Threads 10
./out/kinetra_drive.exe --config configs/v8.json --autopilot --seconds 42 --threads 10 --capture captures/drive.bmp --log captures/drive.txt
./out/kinetra_drive.exe --config configs/v8.json --autopilot --seconds 4 --threads 10 --camera engine --capture captures/engine.bmp --log captures/engine.txt
./out/kinetra_cli.exe --config configs/v8.json --drive --autopilot --seconds 45 --threads 10 --trace captures/drive.csv --audio --wav captures/drive.wav

# Existing benchmark/audio scripts
./scripts/benchmark.ps1 -Cuda
python scripts/record_scenarios.py --exe out/kinetra_cli.exe --threads 4 --output captures/audio
python scripts/mesh_study.py --exe out/kinetra_cli.exe --threads 4
```

## Intermittent idle exhaust tone after driving (2026-12-18)

- Fixed V8/DCT stationary idle tonal bursts: `Engine` allocated resonator/crossover pipes without calling `setGeometry()`, so cells kept default `drag=0`, `heat=0`, `wallTemperature=293.15 K`. Hot stagnant gas in those dead-end ducts cooled slowly through collector exchange after driving; the temperature-dependent speed of sound swept their acoustic resonance through idle firing harmonics, creating intermittent 500-1500 Hz energy in `exhaustRunnerPressure` that the 1007/1400 Hz procedural-IR resonances made audible as a separate tone. Configured resonator and crossover pipes with the existing exhaust friction, heat-transfer coefficient and wall temperature in `src/engine.cpp` (not a filter mask).
- Deterministic drive-then-idle reproduction and analysis live in `scripts/idle_after_drive_replay.py` and `scripts/idle_audio_analysis.py`; regression check in `tests/validation.cpp` verifies resonator/crossover thermal/friction geometry for crossover 0/1/2. Before/after exhaust-only PCM: 900-1100 Hz ratio max/min 4.07 -> 1.38, median 0.0664 -> 0.0373; 1300-1500 Hz median 0.0585 -> 0.0105. CPU build `-Test` 2/2 pass; details in `AUDIO_QUALITY.md` and `VALIDATION.md`. CUDA tests not rerun in this checkpoint.

Persistent docs to update when continuing: `PROGRESS.md`, `NEXT_STEPS.md`, `ARCHITECTURE.md`, `BENCHMARKS.md`, `VALIDATION.md`, `AUDIO_QUALITY.md`, this file. Commit stable checkpoints; keep `build/`, `out/`, `captures/` out of git.
