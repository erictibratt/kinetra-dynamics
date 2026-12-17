# From engine simulator to complete 3D car simulator

## Goal

Turn Kinetra Dynamics into a physics-complete, drivable 3D car simulator built around the existing validated V8 engine.

User-confirmed priorities and scope (2026-12-17):

- **Physics completeness first.** Engine internals stay as validated; the rest of the car gets full reduced-order vehicle dynamics.
- **OpenGL 3D presentation.** Procedural car, moving simulated parts, engine/driveline cutaway, cameras and HUD are required. Focus is on showing the simulated systems accurately, not on large scenery or a full cockpit interior.
- **The existing oval is enough for now.** No GP-style track is required; the track model must still support 3D elevation, banking, surface normals and grip for physics and validation.
- **Target car:** R8-like mid-engine layout with AWD as default and a configurable RWD/FWD driveline layout.
- **Drivetrain fidelity:** rotational dynamics, clutch, gearbox ratios, centre/rear limited-slip differentials, halfshafts and energy losses; no gear-tooth contact simulation.
- Engine zero-load physics parity, SI units, deterministic controls and renderer-independent core remain mandatory.

## Definition of done

- Start the 3D app, see the oval in 3D and a procedural car whose wheels, steering, suspension, engine internals and driveline move from the real simulation state.
- Drive with keyboard and gamepad/analog controls; chase, cockpit, orbit and cutaway cameras; HUD with speed, RPM, gear, pedals, lap times and wheel/suspension debug data.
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
- `src/cli.cpp`: headless `--drive` trace with roll/pitch/height, wheel loads, suspension travel and per-wheel drive torque.
- Desktop: replace the GDI top-down app with an OpenGL 3D app (`kinetra_drive.exe`): worker-threaded `DriveSession` + `Acoustics`/`WavePlayer`, snapshot publication, procedural meshes for oval/car/engine/driveline/suspension, chase/cockpit/orbit/cutaway cameras, HUD, keyboard and XInput gamepad, `--autopilot --capture --log` smoke mode.

## Phases

| Phase | Deliverable | Acceptance |
|---|---|---|
| 0 | Plan and decisions recorded | `CAR_SIM_PLAN.md`; existing engine untouched |
| 1 | 3D vehicle dynamics core: math, tire camber, 14-DOF chassis/suspension/tires, per-wheel drive/brake API | Static tire/suspension equilibrium, heave damping, elevated plane, straight acceleration/symmetry, braking to rest, cornering yaw/lateral/roll, tire camber tests; existing drive tests pass |
| 2 | Complete driveline: AWD default, centre split, front/rear LSD, per-wheel drive torque and reflected inertia in DriveSession | Torque split 0.40 front, LSD transfer sign/cap, RWD isolation, reflected inertia distribution; drive launch/autopilot tests pass |
| 3 | 3D track surface and session integration: elevation/banking/normal/grip, extended CLI telemetry | 3D arc length, banked surface height/normal/grip, banking validation, elevated session start; parity of engine zero-load trace |
| 4 | OpenGL 3D drive app: procedural car/oval, engine internals, driveline, suspension/wheels/steering/brakes visualization, cameras, HUD, cutaway, audio, keyboard/gamepad, capture/log | 3D captures from chase/cockpit/orbit/cutaway; moving parts driven by snapshots; 60 FPS target; capture/log smoke runs pass |
| 5 | Interactive polish and headless/desktop validation | Posted-key manual throttle/steer/reset/shift checks, autopilot lap, zero audio starvation in target runs, camera/gamepad wiring |
| 6 | Calibration/tests/docs/preformance | CPU 2/2 and CUDA 4/4 tests pass, CLI parity byte-identical, docs updated, installed `out/` binaries |

## Current status

- Phase 0: decisions recorded above.
- Phase 1: implemented and tested — `math.hpp`, cambered combined-slip tire, 14-DOF chassis/suspension/tires, kinematic camber/bump steer, per-wheel drive/brake API and wheel-load reporting. Static equilibrium sums both tire load and sprung suspension force to 1.0; heave settles to 6e-7 m; elevated plane, straight acceleration/symmetry, braking and cornering (roll 0.044 rad, yaw +0.57 rad/s, 11.0 m/s^2) pass.
- Phase 2: implemented and tested — AWD default with 0.40 front torque share, open-differential power/acceleration aggregation, front/rear/centre LSD transfer with caps, RWD/FWD isolation, reflected inertia distribution and per-wheel torque handoff into `Vehicle`. `DriveSession` traction control and telemetry use the per-wheel states.
- Phase 3: implemented and tested — 3D centerline with elevation and banking, 3D arc length, surface height/normal/grip query, elevated/banked session start and driving test, track run-off barrier limits with dissipative penetration correction/impulse, extended CLI trace with roll/pitch/height, wheel loads, suspension travel, per-wheel drive torque and barrier contact. Baseline engine zero-load trace remains byte-identical.
- Phase 4: implemented — GDI top-down app replaced by an OpenGL 3D `kinetra_drive.exe`: procedural oval/ground/trees/start gantry, procedural car with interior and body, animated engine internals (crank, rods, pistons, cams, valve lift, plenum/exhaust), transaxle gears, propshaft, differentials, rotating halfshafts, double-wishbone arms, coilover springs/dampers and steering links, spinning wheels/tires/rims/brake discs/calipers, chase/hood/orbit/engine-cutaway cameras, 5×7 HUD with physics telemetry, keyboard/mouse and XInput gamepad polling, live engine audio, capture BMP and log.
- Phase 5: implemented — game loop at 16.67 ms with precise pacing, posted-key manual throttle/steer verification, 50 s autopilot capture completing a lap, cutaway/engine view, `--camera`/`--cutaway` options, `scripts/drive3d_smoke.ps1`.
- Phase 6: CPU 2/2 and CUDA 4/4 tests pass; engine parity byte-identical; installed `out/` binaries verified; documentation updated.

Measured on the host (RTX 3060 Ti, OpenGL 4.6.0 NVIDIA 616.56, MSVC 19.44):

- 42 s 3D autopilot run of the installed `out/kinetra_drive.exe` at 10 workers: 42.13 simulated s, lap completed with best/last 34.2706 s, stayed on track, physics pacing 1.000×, 61.4 FPS, audio latency ~250 ms, 0 starved blocks, 0 device-queue drains, 2,502 frames.
- Manual posted-key smoke: W acceleration to 108.9 km/h in 3rd gear and A steering off track, 60.9 FPS, physics 0.990×, 0 starved blocks, hardware renderer string logged.
- Four-camera smoke (`scripts/drive3d_smoke.ps1`, 5 s each): chase/cockpit/orbit/engine all exited cleanly with 60.8–62.6 FPS, physics 0.988–0.997×, 0 starved blocks.
- Headless `--drive --autopilot --audio --seconds 4`: 4.0 s simulated in 3.93 s, 191,999 audio frames, peak 0.4606, 0 clipped frames, 41-column trace including per-wheel loads/suspension/drive torque and barrier contact.
- Barrier resolution test: inward normal `(0,-1)` with 0.25 m penetration moved y by `-0.25 m`, reversed 10 m/s outward velocity to `-1.5 m/s` with 0.15 restitution and reduced 5 m/s tangential velocity to `4.0 m/s`; invalid normals rejected; track barrier limit 18 m for the 12 m-wide test circle with 12 m run-off.
- Remaining known limitations: XInput path is wired and compiled but not tested on physical gamepad hardware; vehicle/tire/suspension/driveline parameters are provisional; no tire thermal/wear model; gear-tooth contact is not modeled; oval is flat by default although 3D surface/banking is supported and tested.
