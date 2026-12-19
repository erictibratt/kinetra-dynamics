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
- `include/kinetra/track_presets.hpp`, `src/track_presets.cpp`: shared `oval`/`gp`/`drag` track catalog, id/alias parsing, installed-config resolution and track-only preset merging (`configs/r8-oval.json`, `configs/r8-gp.json`, `configs/r8-drag.json`).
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
- Desktop drive view: procedural car/track geometry, chase/front/orbit/engine cameras, HUD (speed, RPM, gear, pedals, clutch, lap times, glass track map with title/length/ribbon/kerbs/start bar/sectors/compass/rotated chevron/ghost path+marker), keyboard/gamepad controls, clickable engine/gearbox/track/driveline selectors (`F1`/`F2`/`F3`/`F4` + checked menus), selectable DCT/MANUAL/SEQUENTIAL/AUTOMATIC gearboxes (DCT default interactive; Shift clutch optional in sequential and required in manual; autopilot defaults to automatic), selectable oval/GP/drag tracks (`--track`) and selectable AWD/RWD/FWD layouts (`--driveline`/`--layout`).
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
| 3 | Track model, projection/lap logic, headless drive CLI/replay | Track core, lap timer and `DriveSession` integration implemented and tested; headless `--drive`/`--autopilot` CLI with 53-column trace, WAV and audio implemented; JSON track preset with optional centerline/banking implemented; deterministic fixed-step input replay (`--record-replay`/`--play-replay`) and persistent best-lap ghost (`--ghost`) implemented and tested; selectable `oval`/`gp`/`drag` catalog with `--track` and original technical GP preset added |
| 4 | Desktop drive view, procedural car/track, HUD, controls, audio integration | OpenGL 3D `kinetra_drive.exe` implemented and verified: exposed chassis/drivetrain view (no closed car body), animated engine/exhaust/transaxle/propshaft/differentials/suspension/wheels/brakes/steering, PBR/shadow/SSAA rendering, crisp HUD, chase/front/orbit/engine cameras, keyboard/mouse/XInput, live audio, auto-hold/grip-aware steering/ESC, autopilot/capture/log smoke mode |
| 5 | AWD/LSD, suspension/elevation/kerbs, driver aids, tire/road audio, ghost/AI | 14-DOF 3D chassis, spring/damper/bump-stop/ARB suspension, kinematic camber/bump steer, AWD with centre/front/rear LSD, 3D banked/elevated track model with run-off barrier response, TC/ABS/auto shift, persistent best-lap ghost storage and rendered ghost overlay implemented; tire/road audio, kerb physics geometry and AI pending |

## Current drive baseline (2026-12-17)

- `kinetra::DriveSession` combines the validated engine, AWD `Driveline` (per-wheel torque/LSD), 14-DOF 3D `Vehicle` (Ackermann front axle), 3D `Track` and `LapTimer`. It owns automatic starter and selectable gearbox control: DCT (0.035 s automatic shifts with partial throttle handover and clutch-free E/Q override held for 3 s), MANUAL (E/Q requires Shift clutch, 0.08 s shift), SEQUENTIAL (clutch-free E/Q, 0.05 s shift, optional Shift clutch), and AUTOMATIC (sport schedule: 0.08 s shifts, per-engine dyno/driveline-calibrated throttle-dependent upshift safely below the configured limiter with a legacy limiter-capped fallback for uncalibrated custom configs, rev-match blipped braking downshifts, kickdown with anti-hunt target hysteresis; see `VALIDATION.md`); DCT is a reduced-order dual-clutch controller on the existing driveline rather than a separate two-clutch hardware model. It also includes Forza-style speed-sensitive yaw-rate-target PI steering trim with automatic countersteer and 0.0020 rad/(m/s²) understeer-gradient compensation (12 m/s² / 92% nominal-grip target; trim limit 0.14 rad; steering authority decoupled from surface grip so grass still steers), optional rear-biased stability/ESC braking, traction control/ABS, auto-hold, drive-mode idle governor, off-track grip loss, barrier resolution, reverse gear, reset and per-engine-state callbacks for audio including procedural tire squeal. Anti-roll balance is 8 kN/m front / 13 kN/m rear (roll share near the 43% front weight share). Parameters remain provisional uncalibrated estimates.
- Headless CLI: `kinetra_cli --config configs/v8.json --drive --autopilot --seconds 45 --threads 10 --preset configs/r8-oval.json --trace captures/drive.csv --audio --wav captures/drive.wav` runs the full loop without Win32; 54-column trace adds steering angle/lateral acceleration/limit/front slip, per-wheel slip/lateral force and `driveline_layout`. `--track oval|gp|drag` selects a catalog track (replacing only the track section of any `--preset` vehicle/driveline), `--driveline awd|rwd|fwd` (alias `--layout`) replaces only the preset's `driveline.layout` (preserving gear ratios, LSD settings, front torque share, custom preset vehicle/track fields; aliases `all-wheel-drive`/`rear-wheel-drive`/`front-wheel-drive` and case variations accepted, invalid values rejected), and output logs `track=` and `driveline_layout=`. `--record-replay`/`--play-replay` replay exact input frames, and `--ghost FILE` stores/seeds the best-lap path. Zero-load `--scenario start` trace remains byte-identical to the baseline. Selectable layouts (2026-12-18): shared helpers `driveLayoutPresets`/`driveLayoutId`/`driveLayoutLabel`/`parseDriveLayout` live in `driveline.hpp/cpp`, `applyDriveLayout` in `presets.hpp/cpp`; RWD routes drive torque only to rear wheels, FWD only to front, AWD uses configured `front_torque_share` (0.40 default); the 3D drive HUD adds a clickable **DRIVELINE** selector with checked AWD/RWD/FWD menu and `F4` cycling below TRACK, restarting the session while preserving engine/gearbox/track/ghost and updating renderer driveline visuals; `--driveline` sets initial selection. These are reduced-order torque-routing modes sharing gear ratios/LSD/torque-share parameters, not separate transmission hardware.

- Selectable tracks/map/renderer rework (2026-12-18): `configs/r8-gp.json` is an original smooth 580-point closed technical GP circuit (length ~1145.79 m, width 14 m, 12 m run-off, 220 m main straight ahead of the start line plus 40 m straight/grid area behind it, left hairpin R30, right-left esses/chicane technical complex with corners R38-60, moderate elevation -2.73 to +0.89 m, banking up to ±0.045 rad, zero self-intersections, with start line/tangent +x and clear launch run-off). Default procedural oval and 192-point/3376.87 m drag geometry are unchanged. Shared `track_presets` catalog drives `--track` in CLI/desktop and the TRACK HUD selector/F3 menu; selecting a track starts a fresh session preserving engine/gearbox/vehicle/driveline, updates `DrivePreset::track`, `trackConfig_`, `track_`, track length, renderer static world/minimap, start pose, lap timer, ghost (cleared if it belonged to the old track) and skid marks. `src/drive_track_visuals.hpp` replaces hardcoded oval geometry with bounds-driven terrain (surface-following grass grid for GP elevation/banking), variable PBR asphalt, edge lines, raised red/white kerbs, run-off apron/gravel traps, continuous red/white barrier walls with caps/inner/outer faces, checkered start line, grid boxes, metal start gantry with two-sided checkered header/light pods and deterministic track-specific outside-barrier dressing (oval trees/grandstands; GP woodland/marshal posts/distance boards/stands; drag timing tower/start lights/concrete apron/lane dashes/grandstand/tyre walls). `Renderer::rebuildTrack` reuses static VAO/VBO and the map VBO across track switches (no context recreation/GL leak). `src/drive_minimap.hpp` replaces the two-line map with a rounded glass panel titled by track name and length, auto-fit mitered road ribbon using actual width with a minimum legible pixel width, layered border/edge/asphalt highlight, corner kerb blocks, checkered start bar, sector ticks, north compass, rotated outlined car chevron and optional ghost path/marker; the static map VBO and responsive shared layout avoid overlap with the dyno chart. Validation adds track catalog parse/alias/reject, GP geometry (closed/finite/bounds/length/spacing/min radius/both turn directions/self-intersection/separation/banking/surface), custom vehicle/driveline preservation across repeated `applyTrackPreset`, default-oval/drag invariants and GP session start; headless `--track gp` autopilot lap, installed F3/menu switches and per-track screenshots are recorded in `VALIDATION.md` and `HANDOFF.md`.
- Desktop: `out\kinetra_drive.exe --config configs/v8.json` (with optional `--driveline awd|rwd|fwd` / `--layout`) opens the OpenGL 3D drivetrain-focused view (exposed tubular frame, engine internals, exhaust, transaxle, propshaft, differentials, halfshafts, suspension, steering, wheels/brakes; no closed car body). PBR-style shading, shadow map, 1.5× SSAA and crisp GDI-font HUD. Controls: W/Up throttle, S/Down brake, A/D or Left/Right steer, Space handbrake, Shift clutch (required for manual shifts; optional free-rev clutch in sequential), E/Q upshift/downshift (E/Q also overrides DCT without a clutch), R reverse, Backspace reset, V/1-4 Chase/Front/Orbit/Engine cameras, F1 engine, F2 gearbox, F3 track, F4 driveline layout (AWD/RWD/FWD), mouse drag orbit in Orbit/Engine views, wheel zoom, Esc quit; `--gearbox dct|manual|sequential|automatic` (aliases `--dct|--manual|--sequential|--automatic`) selects the gearbox and `--autopilot` defaults to automatic unless specified. Full details in `README.md` and `HANDOFF.md`.
- Measured baseline after all checkpoints: installed `out/kinetra_drive.exe` 45 s preset+ghost autopilot standing lap `26.0273 s` at `1.000000×` physics pacing, 60.00 FPS, render CPU 2.26 ms, 0 starved blocks/drains; 120 s long run 4 laps with flying best `23.9066 s`, `0.999999×` physics, 59.99 FPS, 0 starved/drains, stable memory plateau; headless 45 s RTF `1.289×` (20 kHz multirate vehicle), deterministic replay trace byte-identical, ghost persistence verified; four-camera smoke ~60 FPS / 0 starved.
- Remaining: measured calibration/tuning (tire curves, aero, suspension/driveline parameters), physical gamepad test/hardware, tire thermal/wear, optional tire/road audio, kerb physics geometry (visual kerbs exist), GP road-plane elevation has height/banking but no longitudinal grade force, AI driving. See `CAR_SIM_PLAN.md`.

## Open decisions

- Resolved: R8-like mid-engine AWD default with configurable RWD/FWD; interactive drive offers selectable DCT/MANUAL/SEQUENTIAL/AUTOMATIC gearboxes with DCT default (automatic remains available through `--automatic`, `--autopilot`, headless CLI and autopilot validation); flat procedural oval retained (3D elevation/banking support tested). Remaining open items are calibration data and optional future features.

## Live driver-assist toggles (2026-12-19, Agent 18)

- `DriveSession` exposes the six existing driver aids as atomic runtime toggles (`setAssistEnabled`/`setAssists`/`assists` with `DriveAssist`, `DriveAssistSettings`, `parseDriveAssist`, `parseDriveAssistToggle` and the `driveAssistPresets` catalog `tc`, `abs`, `esc`, `steering-assist`, `auto-hold`, `idle-assist`). Defaults remain all on; only existing branch guards in `advance` read the per-substep snapshot; toggling preserves time/position/gear/engine/driveline state and repeated schedules are bit-identical. Steering yaw assist off removes yaw-rate target PI trim/countersteer while the speed-sensitive steering feedforward remains active.
- Desktop HUD adds clickable checked **ASSISTS** selector at `(18,416,282,46)` below DRIVELINE, `F5` menu open, `Ctrl+1-6` direct toggles, `ALL ON`/`n/6 ON` summary and compact sidebar `TC/ABS/ESC/STEER/HOLD/IDLE` `ON`/`OFF`/`ACT` rows; live changes pass through mutex-protected `SharedInput` to the worker `setAssists` without session restart and logs add `assist_tc/abs/esc/steering/auto_hold/idle`. CLI/desktop accept `--no-tc`, `--no-abs`, `--no-esc`, `--no-steering-assist`, `--no-auto-hold`, `--no-idle-assist`, positive counterparts and `--assist NAME=on|off` (invalid values rejected; CLI requires drive mode). CLI summary logs six states; drive trace now has **60 columns** with `assist_tc, assist_abs, assist_esc, assist_steering, assist_auto_hold, assist_idle` appended after `driveline_layout`. Docs/validation record deterministic behavior deltas, state-preserved runtime toggles, CPU 2/2 and CUDA 4/4 tests, unchanged zero-load trace `782E729B...D372F`, and HUD layout checks at 1434x869/1280x800/1100x700; no engine/vehicle/tire/suspension/driveline/track/audio/graphics equations or new assist logic changed.
