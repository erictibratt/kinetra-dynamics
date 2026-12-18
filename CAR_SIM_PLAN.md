# From engine simulator to complete 3D car simulator

## Goal

Turn Kinetra Dynamics into a physics-complete, drivable 3D car simulator built around the existing validated V8 engine.

User-confirmed priorities and scope (2026-12-17):

- **Physics completeness first.** Engine internals stay as validated; the rest of the car gets full reduced-order vehicle dynamics.
- **OpenGL 3D presentation.** Exposed drivetrain/chassis visualisation (no closed car body), moving simulated parts, cameras and HUD are required. Focus is on showing the simulated systems accurately, not on large scenery or a full cockpit interior.
- **The existing oval is enough for now.** No GP-style track is required; the track model must still support 3D elevation, banking, surface normals and grip for physics and validation.
- **Target car:** R8-like mid-engine layout with AWD as default and a configurable RWD/FWD driveline layout.
- **Drivetrain fidelity:** rotational dynamics, clutch, gearbox ratios, centre/rear limited-slip differentials, halfshafts and energy losses; no gear-tooth contact simulation.
- Engine zero-load physics parity, SI units, deterministic controls and renderer-independent core remain mandatory.

## Definition of done

- Start the 3D app, see the oval in 3D and an exposed procedural chassis/drivetrain whose wheels, steering, suspension, engine internals and driveline move from the real simulation state.
- Drive with keyboard and gamepad/analog controls; chase, front, orbit and engine cameras; HUD with speed, RPM, gear, pedals, lap times and wheel/suspension debug data.
- The car is simulated by a 14-DOF 3D model: 6-DOF sprung chassis (x, y, z, roll, pitch, yaw), four unsprung vertical wheel DOFs and four wheel-spin DOFs.
- Four-corner spring/damper/bump-stop/anti-roll suspension, cambered combined-slip tires, load transfer, aero, per-wheel AWD drive torque and brakes, ABS/TC, front/rear/centre limited-slip differentials.
- 3D track queries for centerline elevation, banking, surface height/normal and grip; off-track and barrier handling; lap timing.
- Headless drive CLI exports 3D telemetry and WAV; desktop audio uses the existing engine chain through the shared WaveOut player, with zero starved blocks at the target pacing.
- Automated tests cover core physics, track 3D queries, driveline torque split/LSD, headless drive and desktop capture/log smoke runs. Goal: >= 1.0x real-time physics pacing and 60 FPS.

## Architecture

- `include/kinetra/math.hpp`: Vec3, Quat, inertia helpers and body/world transforms (ISO 8855: x forward, y left, z up).
- `tire.hpp/cpp`: combined-slip tire with camber thrust and camber grip loss (extended).
- `vehicle.hpp/cpp`: 14-DOF 3D chassis, suspension, tire contact, per-wheel drive/brake API and wheel-load reporting.
- `driveline.hpp/cpp`: existing clutch/gearbox core plus `coupleWheels` for AWD/RWD/FWD torque split, centre differential and front/rear LSD transfer.
- `track.hpp/cpp`: 3D centerline (x, y, z, banking), 3D arc length, surface plane height/normal/grip query.
- `drive_session.hpp/cpp`: integrated engine + driveline + 3D vehicle + track; surface plane query at the vehicle, per-wheel drive torques and extended telemetry; automatic starter/clutch/shift, TC/ABS, steering assist, autopilot.
- `src/cli.cpp`: headless `--drive` trace with roll/pitch/height, wheel loads, suspension travel and per-wheel drive torque; `--preset FILE`, `--write-preset FILE`, `--profile`.
- `include/kinetra/presets.hpp`, `src/presets.cpp`: declarative validated JSON for `vehicle`, `tire`, `suspension`, `driveline` and `track`; `configs/r8-oval.json` full default preset and `configs/r8-drag.json` flat 1500 m drag-strip circuit, partial overrides, optional explicit centerline/banking; shared by CLI and desktop renderer. Engine configs support selectable `--engine` presets including `configs/inline6.json` (3.246 L inline-six with logical twin 3-into-1 exhaust groups) and `configs/boxer6.json` (992 GT3 RS-inspired 4.0 L boxer-six with 180-degree opposed banks and twin exhaust groups).
- Desktop: replace the GDI top-down app with an OpenGL 3D app (`kinetra_drive.exe`): worker-threaded `DriveSession` + `Acoustics`/`WavePlayer`, snapshot publication/extrapolation, exposed chassis/drivetrain/engine/exhaust/suspension/wheel meshes (no closed body), chase/front/orbit/engine cameras, PBR/shadow/SSAA rendering, HUD, keyboard and XInput gamepad, `--autopilot --capture --log` smoke mode.

## Phases

| Phase | Deliverable | Acceptance |
|---|---|---|
| 0 | Plan and decisions recorded | `CAR_SIM_PLAN.md`; existing engine untouched |
| 1 | 3D vehicle dynamics core: math, tire camber, 14-DOF chassis/suspension/tires, per-wheel drive/brake API | Static tire/suspension equilibrium, heave damping, elevated plane, straight acceleration/symmetry, braking to rest, cornering yaw/lateral/roll, tire camber tests; existing drive tests pass |
| 2 | Complete driveline: AWD default, centre split, front/rear LSD, per-wheel drive torque and reflected inertia in DriveSession | Torque split 0.40 front, LSD transfer sign/cap, RWD isolation, reflected inertia distribution; drive launch/autopilot tests pass |
| 3 | 3D track surface and session integration: elevation/banking/normal/grip, extended CLI telemetry | 3D arc length, banked surface height/normal/grip, banking validation, elevated session start; parity of engine zero-load trace |
| 4 | OpenGL 3D drive app: exposed chassis/oval, engine internals, exhaust, driveline, suspension/wheels/steering/brakes visualization, PBR/shadow/SSAA rendering, cameras, HUD, audio, keyboard/gamepad, capture/log | 3D captures from chase/front/orbit/engine; moving parts driven by snapshots; 60 FPS target; capture/log smoke runs pass |
| 5 | Interactive polish and headless/desktop validation | Posted-key manual throttle/steer/reset/shift checks, autopilot lap, zero audio starvation in target runs, camera/gamepad wiring |
| 6 | Calibration/tests/docs/preformance | CPU 2/2 and CUDA 4/4 tests pass, CLI parity byte-identical, docs updated, installed `out/` binaries |

## Current status

- Phase 0-3: complete and tested (math, cambered tire, 14-DOF chassis/suspension/tires, AWD/LSD driveline, 3D track surface, barrier run-off response, elevation/banked session integration, extended CLI trace). Static equilibrium, heave, elevated plane, straight/braking/cornering, AWD/LSD, 3D banked surface and barrier tests pass; engine zero-load trace parity remains byte-identical.
- Phase 4: complete with the user-requested **drivetrain-focused presentation** — the closed car body/interior was removed. The OpenGL 3D app shows the tubular chassis frame, animated engine internals (crank, rods, pistons, camshafts, valve lift), curved exhaust headers/mufflers/twin tips, intake plenum/trumpets, transaxle casing and gears, propshaft, differentials, CV halfshafts, double-wishbone suspension, coilovers, steering links, twin-spoke wheels/rims and brake discs/calipers. Rendering includes PBR-style lighting/reflections, filmic tone mapping/sRGB, a 2048² PCF shadow map, 1.5× SSAA, crisp GDI-font HUD, chase/front/orbit/engine cameras, keyboard/mouse and dynamic XInput polling, live engine audio, capture/log smoke mode.
- Phase 5: complete — persistent 16.67 ms frame pacing, extrapolated 80 Hz snapshots, frame-time profiling, keyboard steering ramp, grip-aware steering limiter with understeer-gradient slip compensation and 12 m/s² / 92% grip target, rear-biased ESC stability braking, neutral-biased anti-roll balance, drive-mode idle governor, anti-stall declutching/downshifts and auto-hold. Cornering-limit fix raised the oval autopilot lap from 34.29 s to 26.01 s with sustained corners around 74–75 km/h (entry up to 86 km/h, 0 off-track). Posted-key tests confirm A=left and D=right, idle rollback is zero, and `scripts/drive3d_smoke.ps1` passes all four cameras. Realtime margin improved to ~1.29× headless with 20 kHz multirate vehicle coupling, async desktop audio and engine hot-path cleanup; validated JSON vehicle/tire/suspension/driveline/track presets and calibration regression tests (weight/ride frequencies, friction-limit cornering/symmetry, braking distance, timestep convergence, analytical downforce) are implemented.
- Phase 6: complete for this checkpoint - CPU 2/2 and CUDA 4/4 tests pass; engine parity byte-identical; installed `out/` binaries verified. Priority-5 presentation adds the top-center RPM/shift strip, preset-aware track minimap with live car dot, rendered translucent ghost vehicle from `--ghost` best-lap files, and preset-consistent renderer geometry. Driver-input polish adds Forza-style speed-sensitive/yaw-rate PI steering with automatic countersteer, Ackermann front-axle wheel angles, nominal-grip steering authority so grass/run-off retains front wheel lock, faster keyboard ramps (0.14/0.09 s), sport automatic shifting (4800–7400 RPM throttle-dependent upshift, 0.08 s shifts, multi-gear braking downshift with rev-match blip), and direct reverse gear `R` (Backspace reset). Presentation adds persistent asphalt skid-mark ribbons and a procedural `TireAudio` squeal synth layer driven by per-wheel slip and speed; the squeal mix is temporarily disabled via `tireSquealMixEnabled=false` while the tone is retuned.

Measured on the host (RTX 3060 Ti, OpenGL 4.6.0 NVIDIA 616.56, MSVC 19.44):

- Final installed `out/kinetra_drive.exe` 45 s 3D autopilot run at 10 workers with preset+ghost: 45.126 simulated s, standing lap `26.0273 s`, stayed on track, physics pacing `1.000000×`, 60.00 FPS average, render CPU `2.26 ms`, HUD `0.097 ms`, 0 starved audio blocks, 0 device-queue drains, 2,683 frames, no error.
- 120 s long run at 10 workers (preset+ghost): 120.14 simulated s, 4 laps, flying best `23.9066 s` (last `24.0268 s`), 0 off-track/barrier, physics `0.999999×`, 59.99 FPS avg, p99 `20.25 ms`, render CPU `2.15 ms`, 0 starved/drains, 7,183 frames, no error; working set settled `111.6–115.2 MiB`, private `177.4–182.9 MiB`, handles stable `430`. Ghost file updated to `23.9066 s` (`59,925` bytes).
- Headless 45 s autopilot: lap `26.03 s`; 20 kHz multirate vehicle checkpoint measured `1.289×` real-time (previous `1.106×`) with 0 off-track/retries; validation autopilot peak lateral `11.36 m/s²`, max offset `2.25 m`; deterministic replay 2 s trace SHA-256 identical; ghost seed persists `best_lap_s` across sessions.
- Four-camera smoke (`scripts/drive3d_smoke.ps1`, installed `out/kinetra_drive.exe`, 5 s each, chase/front/orbit/engine): all exit 0/`ok=True`, 59.92–60.00 FPS, physics `0.9998–1.000×`, 0 starved blocks.
- Presets/replay/telemetry: `configs/r8-oval.json` full default preset and `configs/r8-drag.json` drag-strip preset + `--preset`/`--write-preset`; 53-column drive trace; `--record-replay`/`--play-replay`; `--ghost` storage/seed + translucent desktop ghost overlay, RPM/shift-light strip and track minimap. Full-throttle drag-strip run measured 0–200 km/h in `13.275 s` over `454.34 m` (200.011 km/h, 4th gear, 6873 RPM, 0 off-track).
- Test totals: CPU 2/2 (`validation` 15.91 s, `engine_operations` 6.82 s); CUDA 4/4 (`validation` 16.03 s, `engine_operations` 6.76 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.18 s). CLI engine zero-load parity byte-identical (`3,305,464` bytes, SHA-256 match).

- Presentation/dyno checkpoint: the 3D drive HUD adds a toggleable interactive full-load dyno chart (dedicated DYNO CHART button + `G`, no session restart) with engine RPM on X, torque Nm on the left axis, power kW and metric hk/PS on the right axis, dashed limiter line, max-torque/max-power diamond markers and labels, live cycle-averaged operating-point needle/markers/readout, and a 1.0× background curve cache. Core `dyno_curve.hpp/cpp` reuses the validated `Engine` full-load ramp (extended to each engine's limiter), averages complete 720-degree cycles into 100 RPM bins, computes `P = T * omega` in SI with PS/hk = 735.49875 W, and stores/validates `configs/dyno-curves.csv` by config fingerprint; custom configurations compute on efficiency cores at below-normal priority with progress. Validation covers conversion/consistency, synthetic and real cycle averaging, cache rejection paths, an inline-four partial sweep, all five preset curves, posted-key F1 engine switching across cached curves, F2 gearbox preservation, G/click visibility toggles, four-camera smoke, and 30 s visible/hidden performance runs (`captures/dyno-delivery`, `captures/dyno-perf`). All five selectable engines have physical curves (V8 496.5 N·m / 294.0 kW @ 8221 RPM; inline6 373.3 N·m / 249.0 kW @ 8043; boxer6 495.8 N·m / 389.0 kW @ 8948; inline4 218.5 N·m / 80.7 kW @ 5751; v8-single-intake 494.0 N·m / 288.8 kW @ 8222). See `VALIDATION.md` and `ARCHITECTURE.md`.

Remaining known limitations: XInput path is wired and compiled but not tested on physical gamepad hardware; vehicle/tire/suspension/driveline/track parameters are provisional; no tire thermal/wear model; gear-tooth contact is not modeled; no closed car body by design; oval is flat by default although 3D surface/banking is supported and tested; human listening of low-RPM idle after the governor change remains to be done; uncached custom-engine dyno curves compute in the background while driving (preset curves are precomputed/validated in `configs/dyno-curves.csv`), and the previous 8 s `full-load` scenario retains its target cap at 8000 RPM while the dyno chart continues the same ramp to each limiter (boxer6 peak power therefore appears at 8948 RPM, with 368.6 kW at 8353 RPM matching the earlier binned sweep).
