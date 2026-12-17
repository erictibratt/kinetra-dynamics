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
- Desktop drive view: procedural car/track geometry, chase and cockpit cameras, HUD (speed, RPM, gear, pedals, clutch, lap/sector times), keyboard/gamepad controls with automatic-clutch sequential shifting recommended.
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
| 2 | Four-wheel tires + planar chassis + load transfer + JSON vehicle config | Core tire/vehicle/load-transfer/brakes implemented and tested; JSON vehicle config pending |
| 3 | Track model, projection/lap logic, headless drive CLI/replay | Track core and lap timer implemented and tested; headless drive CLI/replay pending |
| 4 | Desktop drive view, procedural car/track, HUD, controls, audio integration | Not started |
| 5 | AWD/LSD, suspension/elevation/kerbs, driver aids, tire/road audio, ghost/AI | Not started |

## Open decisions

- Start RWD then add AWD, or implement R8-style AWD from Phase 1/2.
- Automatic-clutch sequential shifting default for keyboard/gamepad vs manual-only.
- Track layouts and visual scope (procedural low-poly first).
