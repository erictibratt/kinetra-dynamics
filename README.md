# Kinetra Dynamics

Kinetra is a native Windows engine test bench for an Audi-inspired 4.2 L crossplane V8 and a selectable 3.2 L naturally aspirated inline-six. It combines independent cylinder thermodynamics, bidirectional compressible intake and exhaust flow, a torque-driven crankshaft, an interactive OpenGL viewport and physically sourced stereo audio.

Run `out\kinetra.exe` after building for the engine test bench. Click **Start** to crank the engine. Adjust **Throttle** and **Dyno brake** to change the operating point. **Torque load** switches between manual brake torque and a speed-holding brake controller. The viewport toolbar selects the cutaway, exploded and gas field modes. Drag to orbit, right-drag to pan and scroll to zoom. Space pauses, Enter engages the starter, and Home resets the camera. **Step** advances one physics step while paused.

**Edit JSON**, **Open engine** and **Save engine** expose the entire configuration. Applying an edit rebuilds the simulation and procedural geometry. **Components** controls individual subsystem visibility. Choose an audio device, buffer size or source layer in the side panel. **Record WAV** writes the generated engine stream. **Device test tone** checks the Windows playback path.

## 3D drive mode

Run `out\kinetra_drive.exe --config configs/v8.json` for the OpenGL 3D drivetrain simulator. It combines the validated V8 engine with a 14-DOF 3D vehicle (6-DOF sprung chassis, four suspension corners and four spinning wheels), AWD with centre/rear limited-slip differentials, cambered combined-slip tires, aero, ABS/TC, stability-assist brake vectoring and a 3D track surface model supporting elevation and banking. The presentation is deliberately **not a closed car body**: the tubular chassis frame, engine internals, exhaust headers/mufflers, transaxle, propshaft, differentials, halfshafts, suspension, steering, wheels and brakes are exposed at all times so the simulated drivetrain is visible while driving. Rendering uses PBR-style materials with environment reflections, filmic tone mapping, a directional PCF shadow map, 1.5× supersampling and a GDI Segoe UI font atlas for a crisp HUD.

The engine starts automatically. Use **W/Up** for throttle, **S/Down** for brake, **A/D** or **Left/Right** to steer (responsive keyboard steering ramps in 0.14 s and returns in 0.09 s), **Space** for handbrake, **E/Shift** to upshift, **Q/Ctrl** to downshift, **R** to engage reverse near standstill, **Backspace** to reset on the start line, **V** or **1-4** to cycle Chase, Front, Orbit and Engine cameras, and **Esc** to quit. In Orbit and Engine views, drag with the left mouse button to orbit and use the mouse wheel to zoom. XInput gamepads are polled for steering (left stick, 0.12 deadzone), analog triggers/stick, handbrake (A), shift up/down (X/B), reverse (D-pad down) and reset (Y) when connected.

Driving aids keep the car easy to control: auto-hold stops idle creep/rolling at rest, a drive-mode idle governor plus anti-stall declutching keeps the engine above the rough 600-800 RPM band, anti-roll balance is tuned close to neutral, and optional rear-biased stability control brakes individual wheels on yaw error. Steering uses a Forza-style speed-sensitive yaw-rate target: low speed allows full lock, while at speed the wheel angle shrinks toward the grip-limited value. Steering availability is based on nominal tire capability rather than current surface grip, so grass and run-off do not collapse the front wheel lock; surface grip still limits actual tire force while the yaw PID/ESC assists rotation. A PI steering trim regulates actual yaw rate toward the requested target (adding angle under understeer and countersteering on oversteer), combined with longitudinal friction reserve, an understeer-gradient slip-angle term and a 12 m/s2 / 92% nominal grip ceiling. The front axle uses Ackermann geometry so the inner wheel steers more than the outer wheel. The automatic gearbox defaults to a sport schedule: upshifts range from 4800 RPM at light throttle to 7400 RPM at full throttle, shift time is 0.08 s, braking downshifts at 3200 RPM with multi-gear selection up to 6200 RPM, and downshifts receive a rev-match throttle blip. The HUD shows actual steering angle, lateral acceleration, cornering lateral limit and front slip angle.

The HUD shows speed, RPM/gear, pedals, clutch, steering, lap/best/last times, track limits, auto-hold/stability/barrier status, body roll/pitch, four-corner tire loads and suspension travel, front/rear drive torque, camera, FPS/1% low, frame time, physics pacing and audio queue health. A top-center 22-segment RPM/shift-light strip with large gear and shift-up warning, plus a lower-left aspect-preserving track map with start marker and live car dot, keep race state readable at a glance; a loaded `--ghost` file draws a translucent exposed-frame ghost vehicle at the stored best-lap pose and marks `GHOST` in the tach strip. Detailed engine internals (crank, rods, pistons, camshafts, valves), exhaust plumbing, flywheel/clutch, gears, propshaft, CV joints/halfshafts, double-wishbone arms, coilovers, steering links, twin-spoke wheels, brake discs and calipers are all driven from the live simulation; the renderer now takes the vehicle geometry/configuration from the active `--preset` (and the track geometry from its track section) so custom presets draw consistently. Tire sliding leaves persistent dark skid-mark ribbons on the asphalt. The procedural tire-squeal synthesis layer (`TireAudio`) and its unit validation remain in the shared audio path, but its mix is temporarily disabled (`tireSquealMixEnabled = false`) while the squeal tone is retuned. Inline-six configurations use an even-fire acoustic profile that merges the two logical 3-cylinder exhaust groups without the V8 bank delay/gain asymmetry, suppressing 1.5/4.5/7.5-order half-order warble and emphasizing the smooth 3rd/6th/9th-order inline-six tone. Vehicle, tire, suspension, driveline and track parameters remain provisional estimates.

For scripted smoke tests and headless driving, use:

```powershell
./scripts/drive3d_smoke.ps1 -Exe out/kinetra_drive.exe -Seconds 5 -Threads 10
./out/kinetra_drive.exe --config configs/v8.json --autopilot --seconds 45 --threads 10 --capture captures/drive.bmp --log captures/drive.txt
./out/kinetra_drive.exe --config configs/v8.json --autopilot --seconds 4 --threads 10 --camera engine --capture captures/engine.bmp --log captures/engine.txt
./out/kinetra_cli.exe --config configs/v8.json --drive --autopilot --seconds 45 --threads 10 --preset configs/r8-oval.json --trace captures/drive.csv --audio --wav captures/drive.wav
```

The desktop drive app uses OpenGL 3.3+ (tested on OpenGL 4.6 NVIDIA) for the 3D scene and the shared WaveOut playback module for engine audio; `--ir FILE.wav` and `--source runner|tailpipe` select the exhaust conditioning source as in the engine bench. `--camera` accepts `chase`, `front` (legacy alias `cockpit`), `orbit` and `engine`; the old `--cutaway` flag is accepted for compatibility but the car shell is no longer drawn. The `CAR_SIM_PLAN.md` document records the physics-first 3D car-simulator design and phase status.

Vehicle, tire, suspension, driveline and track parameters are declarative JSON presets. `configs/r8-oval.json` is the full default preset, and `configs/r8-drag.json` is a flat drag-strip circuit (1500 m outbound straight, 14 m width, 60 m-radius return bends at each end) sharing the same R8-class vehicle/driveline for straight-line acceleration runs such as 0–200 km/h; `--preset FILE` selects one in both `kinetra_drive.exe` and `kinetra_cli --drive`, and `kinetra_cli --write-preset FILE` writes the current/default preset for editing. Fields are optional and override only the corresponding defaults; unknown keys, wrong types, invalid combinations and the wrong number of gear ratios are rejected with explicit errors. The JSON sections are `vehicle`, `tire`, `suspension`, `driveline` (including `"layout": "awd"|"rwd"|"fwd"` and six `gear_ratios`) and `track` (width, grip, run-off, optional `centerline` entries `[x_m, y_m, z_m, banking_rad]` or objects with `x_m`/`y_m`/`z_m`/`banking_rad`; omitting `centerline` keeps the procedural oval). CLI headless driving also accepts `--profile` for per-phase engine timing.

Headless driving supports deterministic fixed-step input replay and persistent best-lap ghost files: `--record-replay FILE` saves every 5 ms input frame (time/step plus throttle, brake, steer, handbrake, clutch, shifts, reset, ignition, reverse); `--play-replay FILE` replays those frames bit-for-bit (without `--autopilot`) and reproduces the same telemetry trace, while still reading legacy 11-column replay files without the reverse field. `--ghost FILE` loads an existing best-lap ghost (time, path, yaw, speed and lateral acceleration at 20 Hz), seeds `best_lap_s` across sessions, writes a new file whenever a faster lap completes, and is supported by both `kinetra_cli --drive` and `kinetra_drive.exe`. The desktop app loads the ghost file at startup for its translucent ghost-vehicle overlay; newly saved best laps update the file for the next session. The CLI drive trace has 53 columns, appending `steer_angle_deg`, `lateral_m_s2`, `lateral_limit_m_s2`, `front_slip_deg`, four slip ratios and four lateral forces after the original 41 columns.

## Build on Windows

Use the x64 MSVC developer environment with a Windows SDK, CMake 3.25 or newer and Ninja available. CUDA builds also require a compatible CUDA Toolkit and MSVC host compiler. The measured configuration used MSVC 19.44, CUDA 13.0 and architecture 86 for the RTX 3060 Ti. The shell script accepts `-ToolchainRoot` for an existing portable `msvc/` and optional `cuda/` toolchain.

```powershell
./scripts/build.ps1 -Test -Install
./scripts/build.ps1 -Cuda -Test -Install
./out/kinetra.exe --config configs/v8.json
```

The desktop application uses Win32, WGL/OpenGL and the Windows wave output API. The portable core and CLI build with a C++20 toolchain using `-DKINETRA_DESKTOP=OFF`. CUDA and runtime-dispatched AVX2 are optional. Set `KINETRA_AVX2=OFF` for the portable scalar code path.

## Headless scenarios and reports

```powershell
New-Item -ItemType Directory -Force captures | Out-Null
./out/kinetra_cli.exe --scenario full-load --threads 4 --seconds 8 --wav captures/full-load.wav --trace captures/full-load.csv
./out/kinetra_cli.exe --scenario start --backend cuda --seconds 0.14
./out/kinetra_bench.exe --cuda --steps 256
python scripts/record_scenarios.py --exe out/kinetra_cli.exe --output captures/audio
python scripts/audio_analysis.py captures/full-load.wav --trace captures/full-load.csv --json captures/full-load.json --svg captures/full-load.svg
python scripts/dyno_report.py captures/full-load.csv --out captures/dyno
python scripts/mesh_study.py --exe out/kinetra_cli.exe --threads 4
python scripts/intake_study.py --exe out/kinetra_cli.exe --threads 4
```

For a held-speed exhaust recording, use `out/kinetra_cli.exe --threads 4 --scenario dyno-hold --target-rpm 2500 --pedal 0.18 --seconds 8 --layer exhaust --wav captures/hold.wav --trace captures/hold.csv`. The passive brake regulates speed after startup. Select a settled window and use its recorded `rpm` and `brake_nm` to match another recording. The workflow and Engine Simulator commands are in [Audio quality](AUDIO_QUALITY.md#held-load-comparison-with-engine-simulator).

Run `out/kinetra_latency.exe --block 512 --queue 1920 --trials 6` on Windows to measure the delay between the playback queue and the OS render loopback. The command uses the release desktop's WaveOut player and needs no OpenGL window. `--devices` lists output and input IDs. [Playback latency protocol](AUDIO_QUALITY.md#playback-latency).

For a reproducible desktop run, use `kinetra.exe --capture captures/view.bmp --log captures/desktop.txt --seconds 8 --threads 4`. Add `--scenario full-load` for the dyno sweep or `--backend cuda` to exercise CUDA alongside OpenGL. The log records rendered frames, engine simulation time, diagnostics and the estimated audio queue latency. The standalone benchmark isolates pipe throughput and checks CPU/CUDA agreement.

The JSON examples include a crossplane V8, an inline four and a 3.2 L inline-six. Select an engine by name with `--engine v8|v8-single-intake|inline4|inline6` in `kinetra_cli.exe`, `kinetra_drive.exe` and `kinetra.exe`, or pass `--config FILE` directly; the default remains V8. Units appear in JSON keys. A valve array gives crank degrees for opening and closing, lift in meters, valve head diameter in meters, and an optional dimensionless nose-shape coefficient. Crank angle zero corresponds to firing TDC for the relevant cylinder. The default `crank_phase_deg` value of `-1` derives a throw phase from the firing order. The `exhaust_crossover` values are `0` for separate banks, `1` for an H branch, and `2` for a shared X junction.

The mesh study runs the same full-load scenario on 20 mm and 10 mm meshes. It saves the source configurations, synchronized exhaust-only WAVs, engine traces, timing logs and a high-speed comparison in `captures/mesh-study`. The cylinder charge columns in a CLI trace report fresh and residual gas mass at the last scheduled ignition, before fuel injection.

The V8 also has configurable cam phasing. `intake_cam_retard_deg` and `exhaust_cam_retard_deg` set maximum offsets in crank degrees. Positive values delay the corresponding valve events. The speed ramp, minimum pedal and actuator response are configured through the `cam_*` keys. The CLI trace records both actual phase offsets, and the renderer uses them for valve and cam-lobe motion.

`configs/inline6.json` is a 3.246 L naturally aspirated inline-six reference (87 mm bore, 91 mm stroke, 139 mm rods, 11.5:1 compression, firing order 1-5-3-6-2-4, 850 RPM idle, 8100 RPM limiter, dual shared intake branches and two logical 3-cylinder exhaust groups). With `bank_angle_deg = 0`, cylinder stations form one continuous inline row, while `banks` may still split cylinders across two logical exhaust collectors, tailpipes, resonators and stereo audio paths. The 20 mm full-load sweep measured 247.4 kW at 7985 RPM and 372.3 N m peak; see VALIDATION.md for the calibration and mesh comparison.

The reference `configs/v8.json` uses twin inlets and throttles feeding a shared plenum. Use `configs/v8-single-intake.json` for the earlier calibration. `intake_layout` selects one duct with a common plenum (`0`), two ducts with a common plenum (`1`), or two ducts with one plenum per bank (`2`). In twin mode, inlet diameter, length, filter loss and throttle diameter describe each branch. `plenum_m3` is the total volume. `intake_flap_loss_coefficient` controls the additional loss at full flap closure, and the flap opens as speed or pedal approaches the configured `intake_flap_open_*` values. Zero loss disables the flap model. The trace reports both inlet flows, plenum pressures and flap closure.

Set `"gas_model": 1` in a configuration to use temperature- and composition-dependent gas properties in the cylinders, junctions and pipes. CLI and desktop support this setting on CPU and CUDA. The constant-property calibration uses `"gas_model": 0`, also the default when the key is absent.

See [validation](VALIDATION.md), [performance](BENCHMARKS.md), [acoustics](AUDIO_QUALITY.md) and [architecture](ARCHITECTURE.md) for measured results and model limitations.
