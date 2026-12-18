# Driveline, vehicle, tires and race-track plan

## Goal and acceptance criteria

Add a vehicle/driving layer on top of the validated engine without coupling the core to the renderer.

- Engine + driveline + four tires + chassis + track run headless without Win32/OpenGL.
- Engine core tests and traces remain bit-identical when driveline load is disabled.
- Driveline returns a signed crank reaction torque and accounts for clutch slip, gear losses, brakes, tire slip and aero loss in a separate energy ledger.
- Desktop drive mode holds stable rendering and engine audio; driveline/vehicle CPU cost stays well below the engine solver cost.
- Scripted runs are deterministic and vehicle/tire parameters are explicit, documented estimates until measured data exists.

## Architecture

New independent modules:

- `include/kinetra/driveline.hpp`, `src/driveline.cpp`: clutch, gearbox, final drive, differential, brakes, shaft coupling and losses.
- `include/kinetra/tire.hpp`, `src/tire.cpp`: slip, forces, relaxation and rolling resistance.
- `include/kinetra/vehicle.hpp`, `src/vehicle.cpp`: chassis, wheels, load transfer, aero, off-track/wall handling.
- `include/kinetra/track.hpp`, `src/track.cpp`: closed centerline spline, width, surface, nearest-point query, lap timing.
- `include/kinetra/drive_session.hpp`, `src/drive_session.cpp`: combines engine, driveline, vehicle, track, inputs and telemetry.

Engine interface: keep `Control::brake` for dynamometer scenarios; add signed `Control::drivelineTorque` (positive assists crank rotation) with zero default; expose crank inertia from `EngineConfig::inertia + flywheel`; driveline consumes `EngineState::omega`, `shaftTorque`, `starterTorque`, `brakeTorque` and returns the crank reaction torque. Audio continues to consume engine state.

## Physics models

### Driveline
- Clutch: engagement/capacity, sliding friction, exact one-step lock synchronisation, slip-work heat.
- Gearbox: neutral, reverse and configurable forward ratios; shift timing and torque cut in a later phase.
- Final drive/differential: efficiency-aware torque transfer; open/LSD/AWD options later.
- Brakes: service-brake demand produces axle brake torque; static wheel hold and four-wheel bias arrive with the vehicle module.
- Reflected gearbox inertia reported to the wheel side; driveline loses no energy (tested with a work/kinetic-energy ledger).

### Tires
- Four wheels with rotational inertia, brake/drive torque, radius.
- Combined-slip Pacejka or tunable simplified curves with load sensitivity, friction ellipse, relaxation length, low-speed regularization and rolling resistance.
- Quasi-static longitudinal/lateral weight transfer initially; optional four-corner spring/damper body modes later.
- Generic road/semi-slick/slick JSON presets marked as uncalibrated estimates.

### Vehicle and track
- 3-DOF planar chassis initially: position, yaw, longitudinal/lateral velocity, yaw rate; configurable mass, yaw inertia, CG, wheelbase, track width, weight distribution, drag/downforce.
- Track: original procedural JSON centerlines (closed Catmull-Rom/spline), width, surface, kerbs, start/finish line; spatial query for nearest point, lateral offset, arc length; off-track grip loss, barriers/reset, lap/sector timing.
- Start with one handling circuit and one fictional GP-style track; elevation and 3D kerbs later.

## Integration and presentation

- Headless drive CLI/replay exporting telemetry CSV and optional WAV.
- Desktop drive view: procedural car/track geometry, chase and cockpit cameras, HUD (speed, RPM, gear, pedals, clutch, lap/sector times), keyboard/gamepad controls with selectable DCT/MANUAL/SEQUENTIAL/AUTOMATIC gearboxes (DCT default interactive; Shift clutch optional in sequential and required in manual; autopilot defaults to automatic).
- Renderer consumes published vehicle snapshots independently of physics cadence.
- Optional later audio layers: tire squeal/road, wind, transmission whine. Core engine audio remains engine-state driven.

## Validation

- Unit: config validation, ratio mapping, locked acceleration, clutch slip launch, reverse/neutral, brake output, clutch slip-work/gear-loss energy balance, clutch-lock transitions.
- Integration: engine load port parity with zero load; analytical launch; acceleration/braking/coast-down; skidpad; gear shifts; deterministic replay; headless and desktop runs.
- Performance: separately profile engine CFD/coupling/thermo, driveline/vehicle/tires, track queries, audio and rendering; test at fixed simulated duration and report RTF/FPS.

## Phases

| Phase | Deliverable | Status |
|---|---|---|
| 0 | Interface and module boundaries; engine load port | Implemented and tested |
| 1 | Driveline core: clutch, gearbox, final drive, brake output, reflected inertia and losses; unit tests | Implemented and tested |
| 2 | Four-wheel tires + planar chassis + load transfer + JSON vehicle config | Core tire/vehicle/load-transfer/brakes implemented and tested; validated JSON vehicle/tire/suspension/driveline presets implemented (`presets.hpp/cpp`, `configs/r8-oval.json`, CLI/desktop `--preset`) |
| 3 | Track model, projection/lap logic, headless drive CLI/replay | Track core, lap timer and `DriveSession` integration implemented and tested; headless `--drive`/`--autopilot` CLI with 53-column trace, WAV and audio implemented; JSON track preset with optional centerline/banking implemented; deterministic fixed-step input replay (`--record-replay`/`--play-replay`) and persistent best-lap ghost (`--ghost`) implemented and tested |
| 4 | Desktop drive view, procedural car/track, HUD, controls, audio integration | OpenGL 3D `kinetra_drive.exe` implemented and verified: exposed chassis/drivetrain view (no closed car body), animated engine/exhaust/transaxle/propshaft/differentials/suspension/wheels/brakes/steering, PBR/shadow/SSAA rendering, crisp HUD, chase/front/orbit/engine cameras, keyboard/mouse/XInput, live audio, auto-hold/grip-aware steering/ESC, autopilot/capture/log smoke mode |
| 5 | AWD/LSD, suspension/elevation/kerbs, driver aids, tire/road audio, ghost/AI | 14-DOF 3D chassis, spring/damper/bump-stop/ARB suspension, kinematic camber/bump steer, AWD with centre/front/rear LSD, 3D banked/elevated track model with run-off barrier response, TC/ABS/auto shift, persistent best-lap ghost storage and rendered ghost overlay implemented; tire/road audio, kerb physics geometry and AI pending |

## Current drive baseline (2026-12-17)

- `kinetra::DriveSession` combines the validated engine, AWD `Driveline` (per-wheel torque/LSD), 14-DOF 3D `Vehicle` (Ackermann front axle), 3D `Track` and `LapTimer`. It owns automatic starter and selectable gearbox control: DCT (0.035 s automatic shifts with partial throttle handover and clutch-free E/Q override held for 3 s), MANUAL (E/Q requires Shift clutch, 0.08 s shift), SEQUENTIAL (clutch-free E/Q, 0.05 s shift, optional Shift clutch), and AUTOMATIC (sport schedule: 0.08 s shifts, 4800-7400 RPM throttle-dependent upshift, rev-match blipped braking downshifts, kickdown); DCT is a reduced-order dual-clutch controller on the existing driveline rather than a separate two-clutch hardware model. It also includes Forza-style speed-sensitive yaw-rate-target PI steering trim with automatic countersteer and 0.0020 rad/(m/s²) understeer-gradient compensation (12 m/s² / 92% nominal-grip target; trim limit 0.14 rad; steering authority decoupled from surface grip so grass still steers), optional rear-biased stability/ESC braking, traction control/ABS, auto-hold, drive-mode idle governor, off-track grip loss, barrier resolution, reverse gear, reset and per-engine-state callbacks for audio including procedural tire squeal. Anti-roll balance is 8 kN/m front / 13 kN/m rear (roll share near the 43% front weight share). Parameters remain provisional uncalibrated estimates.
- Headless CLI: `kinetra_cli --config configs/v8.json --drive --autopilot --seconds 45 --threads 10 --preset configs/r8-oval.json --trace captures/drive.csv --audio --wav captures/drive.wav` runs the full loop without Win32; 53-column trace adds steering angle/lateral acceleration/limit/front slip and per-wheel slip/lateral force. `--record-replay`/`--play-replay` replay exact input frames, and `--ghost FILE` stores/seeds the best-lap path. Zero-load `--scenario start` trace remains byte-identical to the baseline.
- Desktop: `out\kinetra_drive.exe --config configs/v8.json` opens the OpenGL 3D drivetrain-focused view (exposed tubular frame, engine internals, exhaust, transaxle, propshaft, differentials, halfshafts, suspension, steering, wheels/brakes; no closed car body). PBR-style shading, shadow map, 1.5× SSAA and crisp GDI-font HUD. Controls: W/Up throttle, S/Down brake, A/D or Left/Right steer, Space handbrake, Shift clutch (required for manual shifts; optional free-rev clutch in sequential), E/Q upshift/downshift (E/Q also overrides DCT without a clutch), R reverse, Backspace reset, V/1-4 Chase/Front/Orbit/Engine cameras, F1 engine, F2 gearbox, mouse drag orbit in Orbit/Engine views, wheel zoom, Esc quit; `--gearbox dct|manual|sequential|automatic` (aliases `--dct|--manual|--sequential|--automatic`) selects the gearbox and `--autopilot` defaults to automatic unless specified. Full details in `README.md` and `HANDOFF.md`.
- Measured baseline after all checkpoints: installed `out/kinetra_drive.exe` 45 s preset+ghost autopilot standing lap `26.0273 s` at `1.000000×` physics pacing, 60.00 FPS, render CPU 2.26 ms, 0 starved blocks/drains; 120 s long run 4 laps with flying best `23.9066 s`, `0.999999×` physics, 59.99 FPS, 0 starved/drains, stable memory plateau; headless 45 s RTF `1.289×` (20 kHz multirate vehicle), deterministic replay trace byte-identical, ghost persistence verified; four-camera smoke ~60 FPS / 0 starved.
- Remaining: measured calibration/tuning (tire curves, aero, suspension/driveline parameters), physical gamepad test/hardware, tire thermal/wear, optional tire/road audio, kerbs geometry, visual ghost overlay/AI driving. See `CAR_SIM_PLAN.md`.

## Open decisions

- Resolved: R8-like mid-engine AWD default with configurable RWD/FWD; interactive drive offers selectable DCT/MANUAL/SEQUENTIAL/AUTOMATIC gearboxes with DCT default (automatic remains available through `--automatic`, `--autopilot`, headless CLI and autopilot validation); flat procedural oval retained (3D elevation/banking support tested). Remaining open items are calibration data and optional future features.
