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
- `include/kinetra/presets.hpp`, `src/presets.cpp`: declarative validated JSON for `vehicle`, `tire`, `suspension`, `driveline` and `track`; `configs/r8-oval.json` full default preset, partial overrides, optional explicit centerline/banking; shared by CLI and desktop renderer.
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
- Phase 6: complete for this checkpoint — CPU 2/2 and CUDA 4/4 tests pass; engine parity byte-identical; installed `out/` binaries verified. Priority-5 presentation adds the top-center RPM/shift strip, preset-aware track minimap with live car dot, rendered translucent ghost vehicle from `--ghost` best-lap files, and preset-consistent renderer geometry.

Measured on the host (RTX 3060 Ti, OpenGL 4.6.0 NVIDIA 616.56, MSVC 19.44):

- Final installed `out/kinetra_drive.exe` 45 s 3D autopilot run at 10 workers (cornering fix): 45.144 simulated s, one completed lap with best/last `26.0076 s`, stayed on track, final speed `73.45 km/h`, lateral acceleration `8.69 m/s²` (steering lateral limit `9.43 m/s²`, steer angle `4.41°`, front slip `2.52°`), physics pacing `0.999985×`, 59.99 FPS average, 1% low 54.48 FPS, frame avg `16.67 ms`, p99 `18.36 ms`, render CPU `2.37 ms`, audio latency ~265 ms, 0 starved blocks, 0 device-queue drains, 2,673 frames, no error.
- Headless 45 s autopilot: lap `26.1878 s` (previous 34.2904 s), final speed `74.11 km/h`, sustained bend averages `74.5`/`74.7 km/h` (entry max `86.2 km/h`), max lateral offset `3.33`/`3.81 m` within the 7 m half-width, 0 off-track, 0 barrier contacts; validation autopilot peak lateral `11.36 m/s²` at `73.84 km/h`, max offset `2.25 m`, 0 retries.
- 6 s autopilot capture: 60.00 FPS, 1% low 55.1 FPS, frame avg 16.67 ms, p99 18.13 ms, max 18.72 ms, physics 0.9994×, render CPU 2.49 ms, 0 starved blocks; 12 s run: physics 0.99994×, 0 starved blocks, 0 drains.
- Four-camera smoke (`scripts/drive3d_smoke.ps1`, 5 s each, chase/front/orbit/engine): all exit 0 with ~60.00–60.02 FPS, physics 0.972–0.980× over the short warm-up window, 0 starved blocks.
- Manual posted-key checks: idle hold `x=-70, y=-45`, speed ~0, `auto_hold=1`, 60.0 FPS, 0 starved; `D` held produced `steer=-1`, yaw `-40.35°`, `y=-63.97 m` (right); `A` produced `steer=+1`, yaw `+40.0°`, `y=-26.0 m` (left).
- Headless drive idle: max drift `0 m`, RPM after 2 s 856–1038 settling ~940–950 with ~0.1% ripple; manual braking minimum RPM 808.8 (threshold >780), final speed ~1.6e-11 km/h, auto-hold drift `0 m`.
- Test totals: CPU 2/2 (`validation` 18.34 s, `engine_operations` 7.77 s); CUDA 4/4 (`validation` 18.33 s, `engine_operations` 7.27 s, `cuda_parity` 0.23 s, `cuda_engine_conservation` 10.88 s). CLI engine zero-load parity byte-identical (`3,305,464` bytes, SHA-256 match).

Remaining known limitations: XInput path is wired and compiled but not tested on physical gamepad hardware; vehicle/tire/suspension/driveline/track parameters are provisional; no tire thermal/wear model; gear-tooth contact is not modeled; no closed car body by design; oval is flat by default although 3D surface/banking is supported and tested; human listening of low-RPM idle after the governor change remains to be done.
