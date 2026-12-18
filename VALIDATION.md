# Validation

Run `ctest --test-dir build/cuda -V` for the CPU analytical suite, engine operations, CUDA parity and CUDA engine conservation. A CPU-only build runs the first two cases. The benchmark and trace exporters retain the raw records used by the comparison scripts.

## Fluid solver

| Case | Expected behavior | Representative measured result |
|---|---|---|
| Sod, 400 cells at normalized time 0.2 | Match the exact self-similar solution | Density L1 0.00152, pressure L1 0.00101, velocity L1 0.00287 |
| Sod conservation | Closed boundaries retain mass and energy | Relative drift below 1.4e-14 in both |
| Small traveling acoustic mode | One-period return with low phase and amplitude error | Normalized RMS 0.01215 on 64 cells and 0.00358 on 128, observed grid order 1.76 |
| Dispersion and dissipation | Small per-period change | Phase error 0.00144 rad, amplitude retained 0.99985 at 128 cells |
| Timestep change | RK2 phase error decreases with step size | CFL 0.44 to 0.055 phase difference 0.000391 rad, phase-based temporal order estimate 2.07 |
| Closed-closed resonance | Linear wave returns after twice the acoustic travel time | Period return normalized RMS 8.43e-6 |
| Pulse at closed / pressure-release / characteristic exit | Same-sign / opposite-sign / outgoing transmission | Measured reflected fractions +0.96909, −0.96930 and −0.000039 |
| At-rest area change | Exact geometric pressure balance | Maximum velocity approximately 1.1e-13 m/s |
| Isentropic converging-diverging duct | Steady mass flux through the area change | Maximum relative mass-flow error 0.000359 |
| Choked restriction | Critical mass flux remains constant as downstream pressure falls | 0.239174 kg/s for the test orifice, agreement to 1e-12 kg/s |
| Strong double rarefaction | Physical density and pressure are maintained | Center density 0.03197 and pressure 0.00651 in normalized units |

The outlet model implements a positive-real reduced-order radiation load. The small-signal reflection magnitudes were 0.979 at 300 Hz and 0.432 at 3 kHz, within 0.002 of the corresponding analytical transfer function. The model approximates an unflanged outlet. Pipe bends, the vehicle body, and mean-flow effects on directivity remain calibration factors.

## Engine and junctions

Slider validation checks rod length, displacement, compression ratio and the volume derivative used for pressure torque. The integrated test starts and idles, applies a free-rev command, brakes, stalls and restarts the V8. It verifies gas mass and energy ledgers across the throttle, runners, valves, collector, resonator and outlet interfaces. A second CPU case checks an H crossover. The CUDA engine case uses an X crossover and runs a separate CUDA Sod fixture.

The final recorded CUDA Sod density L1 error was 0.00149, and total gas mass and energy residuals for the coupled X test were 1.83e-17 kg and 8.87e-12 J. The calibrated CPU tests idled near 825 RPM and stopped under brake load. A portable scalar build passed the independent fluid suite and started the inline four.

The additional CPU tests compare a prepared adaptive CFL bound with a fresh scan after accepted steps, first-order reconstruction, state edits and geometry edits. A fixed-step V8 case compares every conserved pipe variable and crank RPM between one and six CPU workers and requires exact equality. Scalar and AVX2 builds both passed these checks.

Single-block CUDA tests use periodic, variable-area pipes with wall heat and drag at 53 and 128 cells. After 81 accepted steps and a rejected nonphysical boundary trial, the maximum pressure deltas against CPU were 7.28e-11 and 1.02e-10 Pa. The tests also compare accepted boundary mass flux, wall heat and CFL and check that the rejected attempt preserves the previously committed report. The coupled X-network mass and energy residuals for this path were 1.29e-17 kg and 5.00e-12 J.

Compute Sanitizer 2025.3.0 ran the CUDA conservation executable under `synccheck` and `memcheck --leak-check full`. Both runs returned 11 because the WDDM debugger interface failed to initialize. The executable itself passed the numerical checks in both cases. GPU synchronization, memory accesses and leak behavior remain unverified by the sanitizer on this host. [NVIDIA Compute Sanitizer documentation](https://docs.nvidia.com/compute-sanitizer/ComputeSanitizer/).

The energy ledger measures the gas domain. Shaft friction and starter work appear in the mechanical equations. The coupling uses a short explicit step and a reduced-order mixed junction without a resolved transverse momentum field. It needs comparison against real port-pressure measurements for detailed blowdown, overlap and pumping validation.

## Temperature-dependent gas properties

The dry-air reference uses mole proportions 78.084 N₂, 20.946 O₂ and 0.934 Ar. The product reference uses complete stoichiometric oxidation of iso-octane with that oxidizer. The five NASA7 species curves give reference `cv` and sensible internal energy using a common zero. Below 300 K the reference integral uses the 300 K heat capacity. From 300 K through 3,500 K the fit minimizes squared relative errors in both `cv` and `u/T` at 10 K intervals. A grid search over the common onset from 250 to 450 K in 10 K increments and scale from 1,000 to 4,000 K in 50 K increments gave 430 K and 2,150 K. The linear heat-capacity coefficients were fitted separately for the end members. Over the reference range, maximum errors in `cv` were 2.03% for air and 3.16% for products, and maximum errors in sensible energy were 0.30% and 1.21%, respectively. [GRI-Mech species data](https://cantera.org/stable/examples/input/gri30.html).

The thermal suite checks energy and enthalpy inversion at three mixture fractions, primitive/conservative conversion and a 12.5:1 closed compression from 320 K. The 256-step compression gave 1.42e-6 relative isentropic error against numerical integration of `cv(T)/T`. The 128-cell hot-product acoustic wave gave 0.00358 normalized RMS pressure error after one period. A periodic isothermal contact conserved fresh-air mass within 1e-12 relative. Reconstructing both partial densities reduced its maximum pressure error from 1.47e-3 Pa to below 3e-10 Pa in scalar and AVX2 builds. Other checks cover the locally frozen choked mass-flow limit, reversal, direct and cached CFL bounds, and exact fixed-step CPU worker parity.

The CPU and CUDA four-stroke X-network tests both reached 1,938 RPM after 0.32 s and sustained combustion beyond starter free speed. Gas mass and energy residuals were below 3e-16 kg and 1.4e-10 J. CPU/CUDA maximum pressure differences were below 4.1e-10 Pa in both 53-cell and 149-cell mixed-gas pipes. These cases include fused and graph-batched CUDA execution and a rejected nonphysical boundary trial.

The inline-four preset also started with the temperature-dependent option. The two-worker CPU run reached 1,769 RPM in 0.6 simulated seconds with zero first-order fallbacks or timestep retries.

Two eight-second full-load sweeps used the same V8 geometry, cam map, fuel command and 20 mm grid. The constant-property run used four CPU workers and the temperature-dependent run used one. All values in the table are means in the 50 RPM bin centered at 7,800 RPM.

| Quantity | Constant properties | Temperature dependent |
|---|---:|---:|
| Mean speed, RPM | 7,800.3 | 7,803.2 |
| Cylinder 1 fresh charge at spark, mg | 437.91 | 431.26 |
| Indicated torque, N·m | 390.5 | 295.7 |
| Shaft power, kW | 285.84 | 208.49 |
| Mean collector temperature, K | 1,261 | 1,322 |

Across each complete sweep, net cylinder work was 1.799 and 1.341 MJ from 3.279 and 3.138 MJ of combustion heat. During the 6.8–7.6 s holds, the mean sampled peak fresh mass while the intake valve was open exceeded fresh mass at closure by less than 0.12 mg in either model. This resolves the charge change at the trace cadence of 4 kHz. The holds settled at 8,108 and 7,870 RPM, respectively. Within the thermal hold, the 429 mg trapped fresh charge was roughly 68% of the mass in a swept cylinder volume of room-temperature air. The rated-point charge differs by 1.5% between models, while indicated torque differs by 24%. The current default keeps the calibrated constant-property map. Rated output in the temperature-dependent option remains 32.5% below the published reference and requires separate calibration of cylinder filling, combustion and heat transfer.

An intermediate reconstruction that limited total and fresh density independently preserved pressure in the contact test, but forced a first-order step on 82% of a thermal V8 full-load sweep. The final limiter reconstructs both partial densities separately. It preserved the isothermal contact and completed 759,339 coupled steps in the eight-second sweep with zero first-order fallbacks or timestep retries. The residuals over that sweep were 1.72e-15 kg and 7.21e-8 J.

## Dynamometer

Use the full-load sweep and `scripts/dyno_report.py` for binned shaft torque, shaft power, manifold pressure and exhaust temperature. Bins represent transient load-sweep averages with at least 40 measured points. Audi's publication lists 430 N·m at 4,500–6,000 RPM and 309 kW at 7,800 RPM. The engine is inspired by the early R8. Its current high-speed cylinder filling underpredicts published power. [Audi technical data](https://www.ausmotive.com/downloads/Audi/R8-tech-data.pdf).

The original uncalibrated setup produced about 396 N·m at 4,500 RPM, 323 N·m at 6,000 RPM and 200 kW near 7,800 RPM. The calibration varied runner geometry and valve events. The selected candidate uses 198 mm intake runners, 340 mm exhaust primaries and the flattened valve lift profiles in `configs/v8.json`. Its fixed-cam development sweep gave approximately 448 N·m at 4,500 RPM, 389 N·m at 6,000 RPM and 263 kW in the 7,750 RPM band. The prototype manifold dimensions remain model assumptions. [Audi service training on the related high-revving 4.2 FSI](https://doczz.net/doc/2210488/ssp377-audi-4.2-litre-v8-fsi-engine).

At 30% pedal, the partial-load recording averaged approximately 388 N·m and 81.6 kPa manifold pressure in the 3,000 RPM band, and 321 N·m and 74.6 kPa in the 3,500 RPM band. These are transient simulator results from the virtual brake sweep.

## Loaded V8 mesh sensitivity

The same fixed-cam configuration from `cbf190e` and full-load input were run with 20 mm and 10 mm cell sizes. Both runs integrated 7.6 s of physical time. The table uses the 6.8–7.6 s high-speed hold, with trapped charge sampled immediately before cylinder 1 ignition.

| Quantity | 20 mm | 10 mm |
|---|---:|---:|
| Mean engine speed, RPM | 8,036.37 | 8,038.72 |
| Mean shaft power, kW | 263.66 | 264.37 |
| Fresh charge per cylinder 1 cycle, mg | 399.90 | 400.96 |
| Residual gas per cylinder 1 cycle, mg | 29.87 | 29.69 |
| Mean plenum pressure, kPa absolute | 98.67 | 98.65 |
| Mean collector pressure, kPa absolute | 126.81 | 126.80 |

The nominal 7,750 RPM sweep bin increased from 263.17 to 263.88 kW. The measured changes in fresh charge and power were below 0.3% on this setup. Fresh charge in the high-speed hold was approximately 64% of the mass in one swept volume filled at the configured ambient density. Grid refinement by itself leaves almost the entire rated-power discrepancy to investigate in breathing, thermal assumptions and calibration. This two-mesh comparison measures sensitivity of this operating point. The analytical propagation and shock tests provide independent solver accuracy and convergence evidence.

The same procedure with the active map gave 287.78 and 288.47 kW during the 20 mm and 10 mm holds at 8,107.87 and 8,109.76 RPM. Cylinder 1 fresh charge increased from 428.82 to 429.67 mg, and residual charge decreased from 29.64 to 29.44 mg. The 7,750 RPM sweep bin rose from 285.14 to 286.38 kW. The finer mesh again made a much smaller difference than the remaining rated-power gap. Reproduce the active-map results with `python scripts/mesh_study.py --exe out/kinetra_cli.exe --threads 4 --output captures/mesh-study-vvt`.

## Cam timing sensitivity with the single-inlet calibration

The following trial configurations shifted the opening and closing event of one cam together. Valve lift, opening duration and the 20 mm network were held fixed. The operating protocol was the 7.6 s full-load sweep.

| Static cam shift | Torque at 4,500 RPM, N·m | Torque at 6,000 RPM, N·m | Power near 7,750 RPM, kW |
|---|---:|---:|---:|
| Baseline fixed timing | 448.4 | 389.3 | 263.2 |
| Intake advanced by 12 crank degrees | 414.3 | 352.5 | 235.6 |
| Intake retarded by 12 crank degrees | 458.7 | 407.1 | 278.0 |
| Intake retarded by 24 crank degrees | 453.0 | 408.3 | 284.3 |
| Intake retarded by 32 crank degrees | 441.3 | 401.9 | 283.8 |
| Exhaust advanced by 10 crank degrees | 428.6 | 361.2 | 230.5 |

The 24-degree trial gave the highest power in this set of static tests. The default map therefore ramps to that intake offset between 4,500 and 6,100 RPM at full pedal. The actuator uses a 0.12 s response and the target fades back to base timing as pedal approaches 55%. The published workshop diagrams identify camshaft adjusters. The map and transient response values are model assumptions guided by these simulation sweeps. [BYH camshaft adjusters](https://charm.li/Audi/2009/R8%20Quattro%20Coupe%20%28423%29%20V8-4.2L%20%28BYH%29/Repair%20and%20Diagnosis/Powertrain%20Management/Computers%20and%20Control%20Systems/Locations/).

The eight-second sweep with the active map reached 24 crank degrees of intake retard and 8,111 RPM. It completed 764,743 coupled steps without a positivity retry or first-order fallback. The full-load sweep produced the following averages in 50 RPM bins with at least 40 samples. For comparison with the static trials above, the wider 250 RPM bin near 7,750 RPM rose from 263.2 to 285.1 kW. The 30% pedal run logged zero intake and exhaust shift throughout.

| Mean speed, RPM | Quantity | Simulated | Published | Difference |
|---:|---|---:|---:|---:|
| 4,500.0 | Shaft torque, N·m | 448.7 | 430 | +4.4% |
| 5,999.6 | Shaft torque, N·m | 410.6 | 430 | −4.5% |
| 7,800.3 | Shaft power, kW | 286.0 | 309 | −7.4% |

Reproduce the 50 RPM bins with `python scripts/dyno_report.py captures/vvt-audio/full-load.csv --out captures/vvt-audio/full-load-dyno-50rpm --bin-rpm 50` after generating the recording matrix. The phasing regression checks config save and load, separate signed intake and exhaust response to increasing speed and pedal, and their decay to base timing when the pedal is released. The scalar, AVX2 and CUDA paths passed the actuator checks. The fixed-step serial and multiworker state comparison also passed.

## Intake topology and charge-motion flaps

`python scripts/intake_study.py --exe out/kinetra_cli.exe --threads 4 --output captures/intake-layout/release/constant` reproduces the constant-property comparison. Add `--thermal` and use a separate output directory for the temperature-dependent option. The eight-second sweeps use nominal 20 mm cells and identical runner, exhaust, cam and combustion settings. The equal-area experiments divide both original diameters by √2 to preserve combined throat and duct areas. The 69 mm branches use 75 mm ducts and the low-load flap map. The flap reaches its open position at rated load.

| Constant-property layout | Torque at 4,500 RPM, N·m | Torque at 6,000 RPM, N·m | Power near 7,800 RPM, kW | Hold power, kW | Hold fresh charge, mg |
|---|---:|---:|---:|---:|---:|
| Single reference | 448.4 | 410.4 | 285.84 | 287.76 | 428.8 |
| Twin shared, equal area | 451.2 | 407.4 | 286.76 | 287.64 | 428.7 |
| Twin split, equal area | 439.7 | 401.3 | 274.58 | 277.55 | 393.2 |
| Twin shared, 69 mm | 449.6 | 409.6 | 289.24 | 292.75 | 434.4 |
| Twin split, 69 mm | 438.7 | 405.5 | 285.44 | 286.78 | 418.9 |

Torque and rated power columns use transient 50 RPM bins. The final two columns average 6.8–7.6 s, where the single and shared 69 mm runs held 8,108 and 8,123 RPM. The new shared layout gained 3.40 kW around rated speed and 4.99 kW during the hold. Expanding the rated bin to 100 and 200 RPM changed the gain to 2.81 and 5.21 kW, respectively. Rated output in the shared preset remains 6.4% below Audi's 309 kW. An exploratory sweep before bypass-area normalization gave 294.54 kW in the 50 RPM bin. The final bypass model normalizes low-load area to the 79 mm single-throttle reference, and the final values above use that release. [Audi rated output](https://www.ausmotive.com/downloads/Audi/R8-tech-data.pdf).

The split 69 mm layout produced 8.03 kPa RMS pressure difference across the banks during the constant-property hold. Its inlet-flow correlation was −0.992. Equal-area splitting raised the pressure difference to 12.36 kPa RMS. The shared model has one pressure state and symmetric inlet flows. These runs show sensitivity to the unresolved acoustic connection inside the reference assembly. With temperature-dependent gas properties, rated-bin power went from 208.49 kW for the single layout to 213.00 kW for the shared 69 mm layout and 207.78 kW for the split 69 mm layout. The thermally perfect option still needs separate calibration. A 0.6 s compatibility check against the previous release gave identical single-inlet PCM and matching numeric values in all 2,401 shared trace rows.

The new reference preset averaged 825 RPM in the automated warm-idle test. At 30% pedal the 3,000 ± 50 RPM transient window averaged 0.824 flap closure, 486 mg of trapped fresh charge in cylinder 1 and 461 N·m. The same setup with the flap open reached 490 mg and 467 N·m in that window. Both spent the final part of the sweep near 3,750 RPM and 387 N·m with the flap effectively open. These simulator results measure the effect of the port restriction at the specified pedal, with operating point controlled by the virtual dynamometer.

Tests check dual-layout and flap configuration round trips, committed plenum routing at each runner, net inflow at both mouths, actuator closure and reopening, and stereo symmetry. In the split cranking check, peak bank pressure differences were 4.13 kPa on the CPU and 4.12 kPa on CUDA. The shared check produced equal pressure in both branches. The 0.23 s constant-property shared and thermally perfect split tests closed the mass and energy ledgers within 1.2e-16 kg and 4.1e-11 J in the CUDA-enabled build.

## Held-speed acoustics

The passive controller regression uses a crank with 0.25 kg·m² inertia and the analytical torque law `250 × pedal − 0.02 × RPM` N·m. At 3,000 RPM and 0.8 pedal the equilibrium brake torque is 140 N·m. A 1 ms integration must settle within 1 RPM and 0.2 N·m of the equilibrium after 9 s. The test also checks the starter transition and brake bounds. Both the scalar and CUDA-enabled builds passed their CTest suites.

The default V8 held 2,500.082 and 4,000.144 mean RPM over 5.75–7.75 s at 0.18 and 0.55 pedal. Both runs completed without limiter steps, numerical retries or first-order fallbacks. Repeated four-worker runs of the 4,000 RPM final build produced byte-identical trace and WAV outputs. The two comparison conditions met the applied mean tolerances of 1 RPM and 3 N·m against the headless GM LS preset. [Commands and acoustic measurements](AUDIO_QUALITY.md#held-load-comparison-with-engine-simulator).

`python -m unittest discover -s tests -p test_audio_analysis.py -v` checks that the 720-degree transform places a synthetic fourth-order signal within 1e-6 dB of its known amplitude, with all other tested orders below −140 dBFS. It also checks time-weighted rotor speed and brake torque against linear telemetry with fractional window boundaries and rejected extrapolation.

`python scripts/record_scenarios.py --exe out/kinetra_cli.exe --threads 4 --output captures/dyno-compare/scenario-regression` regenerated all 12 standard scenarios with the corrected diagnostic. The 64.4 seconds of 48 kHz stereo PCM had zero clipped frames. The engine reported zero retries and first-order fallbacks on all runs.

## Playback latency marker

The platform-independent marker test resamples a 48 kHz chirp to 44.1 kHz, inverts and attenuates it, and mixes it into a low-level interfering tone at a known offset. Detection must recover the exact 44.1 kHz sample with normalized correlation above 0.97. The test also rejects the interference alone and a search window that excludes the marker. [Windows measurement procedure](AUDIO_QUALITY.md#playback-latency).

Both the CPU-only and CUDA-enabled CTest suites passed this test together with the existing validation and engine-operation cases. The Windows endpoint run through the default output measured a 63.2 ms median from ring insertion to the 96 kHz render loopback with 512-frame blocks and a 1,920-frame ring; the full matrix and its caveats are in [Audio quality](AUDIO_QUALITY.md#playback-latency). The same runs recorded the twin-inlet full-load throughput deficit: 0.87× simulated time on four workers with 4,065 starved 256-frame blocks in 60 s, versus zero starved blocks at warm idle. [Benchmarks](BENCHMARKS.md#twin-inlet-real-time-check-and-long-duration-runs).

## Exhaust acoustic chain upgrade

The exhaust chain replaced the old tailpipe boundary-flow default with per-cylinder CFD runner pressure/dynamic sources, Engine Simulator-style conditioning, partitioned FFT convolution, a calibrated deterministic procedural modal IR, runtime WAV IR loading, bank path asymmetry, crank-order 0.5/1.0 tracking notches and post-leveler soft limiting. Intake, mechanical and turbulence paths are unchanged.

Measured on the final build (toolchain `../Fluid Sim 3D/.tools`):

- CPU build: 2/2 CTest cases pass (`validation` 0.68 s, `engine_operations` 8.04 s); the only compiler warning is the pre-existing C4324 padding warning in `Engine::Dispatch::Group`.
- CUDA build (arch 86): 4/4 CTest cases pass (`validation` 0.68 s, `engine_operations` 7.50 s, `cuda_parity` 0.24 s, `cuda_engine_conservation` 11.85 s).
- CLI physics parity: `kinetra_cli --config configs/v8.json --scenario start --seconds 2 --threads 4 --trace` produced a CSV byte-identical to the saved pre-upgrade opt1 baseline (`3,305,464` bytes, SHA-256 match; same steps, RPM, pressure, energy and mass ledgers).
- New `audioChain` validation test: partitioned FFT convolution matched direct convolution to a maximum relative error of `1.49e-7`; default procedural output was bit-identical across two instances; a valid WAV IR loaded, changed output, stayed finite and below full scale; loading a 44.1 kHz WAV and restoring the procedural IR reproduced the default output bit-for-bit; silent and non-WAV files were rejected; 96 kHz frame counts and output values were valid; and the tailpipe source differed from the runner source with nonzero finite output.
- Synthetic 48/96 kHz and IR tests cover the new APIs; the old 48/96 kHz scenario residual measurements and 12-scenario matrices in `AUDIO_QUALITY.md` were recorded with the previous acoustic chain and were not regenerated for this checkpoint.

## Driveline Phase 1

The engine now has a signed `Control::drivelineTorque` load port and publishes `EngineState::starterTorque` and `drivelineTorque`. `kinetra::Driveline` implements provisional gear ratios/final drive, sliding and locked clutch torque, reflected gearbox inertia, gear efficiency losses and brake torque output.

Verified on the release build:

- CPU build: 2/2 tests pass (`validation`, `engine_operations`).
- CUDA build: 4/4 tests pass (`validation`, `engine_operations`, `cuda_parity`, `cuda_engine_conservation`).
- Clutch slip launch work/kinetic-energy ledger residual fraction: `2.104e-5`; locked acceleration error: `0`; locked clutch post-launch slip below `1e-6` rad/s.
- Engine load-port check: 50 N m external crank torque increased speed by `2.639 rad/s` over 0.02 s with friction disabled.
- CLI `start` trace with default zero driveline torque is byte-identical to the saved baseline (`3,305,464` bytes, SHA-256 match).

## Driveline Phases 2-3 core

- `tireForces` combined-slip model: peak force fraction `1.000`, friction-limit and load-sensitivity checks pass; rolling resistance sign check passes.
- `Vehicle` planar chassis: straight 2,000 N m rear-axle drive reaches `7.34 m/s` after 2 s with zero lateral error and equal rear wheel speeds; braking from 20 m/s reaches `0.28 m/s` within 5 s; 0.15 left steering input produces `+0.59 rad/s` yaw rate and `+10.3 m/s^2` lateral acceleration; config and timestep validation pass.
- `Track`: 100 m-radius synthetic circle length error `1.27e-5`; arc-length sampling, projection/lateral offset, on-track/grip limits, lap completion (`10.8 s`) and wrong-way detection pass.
- CPU build 2/2 and CUDA build 4/4 tests pass; CLI zero-load trace parity remains byte-identical (`3,305,464` bytes). JSON config loading, headless drive integration/CLI and desktop UI are not implemented yet.

## Playable drive baseline

`kinetra::DriveSession` integrates the validated engine, driveline, four-wheel vehicle, track and lap timer. The default oval (14 m wide, 45 m corner radius, ±70 m straights, about 563 m lap), R8-class RWD mass/aero/gearing, semi-slick tires, automatic clutch/shift schedule, steering assist and traction-control/ABS thresholds are provisional, uncalibrated estimates. The desktop app is `kinetra_drive.exe` (GDI top-down view and HUD, keyboard controls, WaveOut audio through the shared `AudioQueue`/`WavePlayer`, worker thread paced to wall time with a 120 ms simulation lead for audio buffering). The headless CLI path is `kinetra_cli --drive [--autopilot]` with drive trace columns (`time_s,x_m,y_m,yaw_deg,speed_m_s,speed_kmh,rpm,gear,target_gear,clutch,throttle,brake,steer,track_s,lateral_m,laps,lap_time_s,best_lap_s,last_lap_s,off_track,shaft_nm,clutch_torque_nm,clutch_slip_rad_s,wheel_torque_nm,clutch_locked`), optional `--audio --wav` and optional runtime `--ir`/`--source`.

Validation on the final release build (toolchain `../Fluid Sim 3D/.tools`):

- CPU build: 2/2 CTest cases pass (`validation` 14.80 s, `engine_operations` 7.32 s). CUDA build (arch 86): 4/4 CTest cases pass (`validation` 14.62 s, `engine_operations` 7.26 s, `cuda_parity` 0.24 s, `cuda_engine_conservation` 10.96 s).
- CLI zero-load parity: `kinetra_cli --config configs/v8.json --scenario start --seconds 2 --threads 4 --trace` is byte-identical to `captures/parity-old.csv` (`3,305,464` bytes, SHA-256 `29BC1ACB...D9940F2`).
- New `driveSession` regression: automatic idle start reached 1061 RPM; full-throttle launch reached 71.53 km/h at 4590 RPM in 2nd gear with finite state and zero engine retries; autopilot advanced 145.3 m around the first corner with maximum absolute lateral offset 3.15 m and stayed on track; per-engine-state callbacks produced 237,599 audio frames with monotonic state timestamps and no `Acoustics` rejection; input reset restored rest/gear 1/lap state while the engine kept running; manual left steer changed yaw by `+0.625 rad`; manual sequential shift request moved target gear to 2 and engaged 2nd gear after the 0.16 s shift timer.
- Headless `--drive --autopilot --audio --seconds 3 --threads 10`: 271,511 engine steps, 0 retries/first-order steps, 143,999 audio frames (3 simulated s), peak 0.4606, RMS 0.1484, 0 clipped frames, 1.055× real-time factor.
- Desktop scripted autopilot 45 s capture (`--threads 10 --capture ... --log ...`): 45.06 simulated s, one completed lap with best/last lap `34.6506 s`, final track position `s=204.3 m`, lateral `-2.24 m`, not off track, physics pacing `1.00×`, 62 FPS in the HUD, audio latency `147 ms`, zero starved blocks and zero device-queue drains. The 45 s capture exercised the launch, upshifts, braking zone and both corners of the oval.
- Interactive control smoke tests via posted Windows key messages: holding W for 7 s accelerated the car to 108.8 km/h at 4861 RPM in 3rd gear (`physics_factor=0.9966`, zero starved audio blocks); holding W plus A produced `steer=-1` and an off-track departure with the low-grip HUD state (`physics_factor=0.9998`, zero starved blocks). Startup audio priming and the 120 ms simulation lead leave no startup underruns in these captures.
- Not yet validated: human driving feel/audio listening in drive mode, measured tire/vehicle/driveline calibration, gamepad/other input devices, long-session drive memory, CUDA drive rendering at larger cell counts, and JSON track/vehicle presets.

## Complete 3D car simulator baseline

The drive layer was upgraded from the provisional planar RWD model and GDI top-down app to a 14-DOF 3D vehicle with AWD driveline and an OpenGL 3D app (`CAR_SIM_PLAN.md`). All vehicle/tire/suspension/driveline/track parameters remain provisional reduced-order estimates.

Physics and core validation:

- `math.hpp` adds body/world vectors, quaternions and inertia conventions (ISO 8855: x forward, y left, z up).
- `Vehicle` is now 14-DOF: 6-DOF sprung chassis with quaternion orientation and gyroscopic terms, four unsprung vertical wheel DOFs, four wheel-spin DOFs, four-corner spring/damper/bump-stop/anti-roll suspension, kinematic camber and bump steer, cambered combined-slip tires, aero drag/downforce, per-wheel drive/brake torques and local surface plane contact.
- `Driveline::coupleWheels` adds AWD (default 0.40 front torque share), RWD/FWD layouts, centre/rear/front LSD transfer with caps, per-wheel torque and reflected-inertia distribution. `DriveSession` uses per-wheel loads/torques, all-driven-wheel traction control, and exposes wheel telemetry.
- `Track` supports 3D centerlines `(x, y, z)`, banking, 3D arc length and a surface query returning height, normal, grip, lateral offset and banking. `DriveSession` places the car on the local surface plane and starts vehicles on elevated/banked tracks.

Measured CTest and headless results on the final release build (toolchain `../Fluid Sim 3D/.tools`):

- CPU build: 2/2 tests pass (`validation` 14.96 s, `engine_operations` 7.09 s). CUDA build (arch 86): 4/4 tests pass (`validation` 14.88 s, `engine_operations` 7.08 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 9.75 s).
- CLI engine zero-load parity remains byte-identical (`3,305,464` bytes, SHA-256 match to `captures/parity-old.csv`).
- Static 3D equilibrium: tire load sum / vehicle weight = `1.0`; suspension force sum / sprung weight = `1.0`; rest state unchanged over 200 steps; heave from +0.04 m settles to `6.0e-7 m`; elevated plane rests at 1.45 m; kinematic camber FL `+0.0057 rad` with symmetric opposite right camber.
- Straight acceleration: `7.83 m/s` after 2 s, lateral error `0`, yaw rate `0`, pitch `-0.0078 rad`; braking from 20 m/s to `0.018 m/s` within 5 s; left steer yaw `+0.574 rad/s`, lateral acceleration `11.0 m/s^2`, roll `0.0437 rad`; tire camber thrust and validation pass.
- AWD: default front torque share `0.400`, rear LSD transfer `200 N m` (capped), RWD front isolation, reflected inertia distribution and per-wheel torque sum violations below 1e-9.
- 3D track: elevated closed loop length `400.04 m`, banked center height `1.0 m`, surface normal z `0.99875`, left/right banking slope match within 1e-6, off-track grip transition and banking validation pass.
- Drive integration: idle start 1061 RPM, full-throttle launch 78.0 km/h in 2nd gear, autopilot 143.8 m advance with max lateral 3.33 m, audio callback 237,599 frames with monotonic timestamps, input reset preserves running engine, manual left steer yaw change `+0.317 rad`, manual sequential shift engages 2nd gear, and an elevated banked oval session starts at z `1.65 m` and continues finite/on-track after throttle.
- Headless `--drive --autopilot --audio --seconds 4 --threads 10`: 369,186 steps, 0 retries/first-order, 4.0 s simulated in 3.93 s (1.017×), 191,999 audio frames, peak 0.4606, 0 clipped frames, 41 trace columns including z/roll/pitch, per-wheel loads, suspension travel, drive torques and barrier contact.
- Barrier/run-off resolution: `applyBarrierImpulse` with inward normal `(0,-1)` and 0.25 m penetration moved the car y by `-0.25 m`, reversed 10 m/s outward velocity to `-1.5 m/s` (0.15 restitution), reduced 5 m/s tangential velocity to `4.0 m/s` (0.20 friction) and rejected a zero normal; `Track::beyondBarrier` accepts 17 m and rejects 19 m against the 18 m limit (12 m width + 12 m run-off). `DriveSession::updateTrack` resolves barrier crossings back onto the run-off and reports `barrier_contact` in telemetry/trace.

OpenGL 3D desktop validation (`kinetra_drive.exe`, RTX 3060 Ti, driver `NVIDIA GeForce RTX 3060 Ti/PCIe/SSE2 | OpenGL 4.6.0 NVIDIA 616.56`):

- Rendering replaces the GDI top-down view: procedural oval/ground/trees/start gantry; procedural car body and interior; animated engine internals (crank, rods, pistons, camshafts, valve lift), transaxle gears, propshaft, differentials, rotating halfshafts, double-wishbone arms, coilover springs/dampers, steering links, wheels/rims/brake discs/calipers; chase, hood/cockpit, orbit and engine-cutaway cameras; 5×7 bitmap HUD; cutaway transparency; `--camera`/`--cutaway` options.
- Game loop replaced Windows timer-driven rendering with a 16.67 ms paced PeekMessage/render/swap loop plus `timeBeginPeriod(1)`, raising measured frame rate from ~42 FPS to ~60 FPS while physics stayed at ~1.00×.
- Final installed `out/kinetra_drive.exe` 42 s 3D autopilot capture at 10 workers: 42.13 simulated s, one completed lap with best/last `34.2706 s`, stayed on track, physics pacing `1.000×`, `61.4 FPS`, 2,502 frames, audio latency `250 ms`, 0 starved blocks, 0 device-queue drains, no error; renderer string `NVIDIA GeForce RTX 3060 Ti/PCIe/SSE2 | OpenGL 4.6.0 NVIDIA 616.56`. An earlier 50 s run on the release build completed a `34.2106 s` lap at 61.0 FPS / 1.000× with zero starved blocks.
- Posted-key manual smoke (no autopilot): throttle reached 108.9 km/h in 3rd gear and left steer produced `steer=-1`, off-track state; `physics_factor=0.9898`, `60.9 FPS`, 0 starved audio blocks.
- `scripts/drive3d_smoke.ps1 -Exe out/kinetra_drive.exe -Seconds 5 -Threads 10`: chase/cockpit/orbit/engine captures all exit 0 with fps 60.8–62.6, physics 0.988–0.997×, 0 starved blocks, capture BMPs and logs produced.
- Not hardware-tested: physical XInput gamepad (dynamic XInput polling is wired and compiles cleanly), long-session drive memory profiling, and measured calibration of provisional vehicle/tire/suspension/driveline/track parameters. No tire thermal/wear or gear-tooth contact model is included.

## Driver-feel, idle/audio and rendering fixes (2026-12-17)

This checkpoint addresses the reported drivability, idle/low-RPM audio, and presentation issues:

- **Steering direction:** desktop keyboard mapping corrected so `A/Left` is positive (left) and `D/Right` is negative (right); the HUD steer bar is mirrored consistently. Vehicle test verifies right steer produces yaw `-0.5745 rad/s`, lateral acceleration `-11.00 m/s^2` and symmetric opposite roll. Posted-key desktop runs: `D` held produced `steer=-1`, yaw `-40.35 deg`, y `-63.97 m` (right, off-track); `A` produced `steer=+1`, yaw `+40.0 deg`, y `-26.0 m` (left, off-track).
- **Easier keyboard driving:** keyboard steering ramps toward 100% in 0.40 s and returns in 0.22 s (a tap is a small correction). `DriveSession` steering assist is now grip-aware: it estimates current tire lateral capacity from per-wheel normal loads, tire load sensitivity and surface grip, reduces the lateral target by the friction reserve left after longitudinal acceleration (initially `steeringGripMargin=0.72`; revised in the cornering section below to 0.92 with a 12 m/s² limit and understeer-gradient compensation), and backs off further when front slip angles approach the tire peak (initially 75% start; revised to 95%). Optional stability assist adds per-wheel ESC braking up to 3,800 N m on yaw-rate error above 0.14 rad/s; `VehicleInput::escBrakeTorque` is validated and tested (negative torque rejected; 4,000 N m per wheel slowed a 20 m/s vehicle to 16.13 m/s in 0.4 s).
- **Auto-hold / no idle rollback:** `DriveOptions::autoHold` applies the service brake below 0.45 m/s when throttle is released and calls `Vehicle::applyStandstillHold` to zero horizontal body velocity, yaw rate and wheel spin. Posted-key idle run (7 s, no input): final speed `6.6e-30 km/h`, position unchanged at `x=-70, y=-45`, `auto_hold=1`, `physics_factor=1.0`, 60.0 FPS, 0 starved blocks. Validation idle drift `0 m`; post-braking auto-hold drift `0 m`.
- **Low-RPM audio/rough-idle root cause:** the engine itself had a slow idle hunt (615–1,063 RPM in the bench start scenario) and the auto clutch dragged the engine into 600–800 RPM during braking. A drive-mode idle governor in `Engine` (selected by new `Control::idleGovernor`, default false so standalone/zero-load traces stay byte-identical) uses predicted-rpm PD + integral control of throttle fraction; drive idle settles around 940–950 RPM with 0.1% ripple after warm-up. The automatic clutch now declutches earlier (`1.8x` idle predicted rpm) with a fast 0.02 s release when coasting/braking, triggers automatic downshifts while declutched, and fixes a rev-match-cut deadlock at low throttle. Validation manual braking minimum RPM rose from ~607–662 to **808.8 RPM**, final speed `1.6e-11 km/h`, auto-hold engaged. Engine zero-load CLI trace remains byte-identical (`3,305,464` bytes, SHA-256 match).
- **Drivetrain-focused rendering (no car shell):** the closed body/interior and cutaway transparency were removed; the default scene now exposes the tubular chassis frame, engine internals, curved exhaust headers, mufflers/twin tips, intake plenum/trumpets, transaxle casing/gears, propshaft, differentials, CV halfshafts, double-wishbone suspension, coilover springs, steering links, wheels/brakes. Cameras are Chase, Front (legacy alias `cockpit`), Orbit and Engine; `--cutaway` is accepted as a no-op compatibility flag.
- **Graphics upgrade:** PBR-style GGX/direct + environment reflection shader with fresnel, filmic tone mapping and sRGB conversion; directional 2048² PCF (5×5) shadow map rendered around the drivetrain; 1.5× supersampled scene framebuffer resolved to the window; crisp Segoe UI HUD font atlas generated with GDI; darker technical proving-ground palette with run-off barrier walls and a properly oriented checkered start gantry; cached local wheel/caliper and static chassis/exhaust/casing meshes plus allocation-free cylinder generation cut dynamic geometry build time from ~4.8 ms to ~1.3–1.9 ms per frame.
- **Frame pacing and diagnostics:** persistent 16.67 ms schedule plus `timeBeginPeriod(1)` replaced the earlier ad-hoc sleep; 80 Hz physics snapshots are extrapolated to render time using velocity/angular-rate/engine-omega dead reckoning; logs/HUD now report average frame time, p99 and max frame time, 1% low FPS, render CPU ms, geometry/shadow/scene/HUD profile, vsync state, auto-hold/stability/barrier flags, x/y/yaw and window dimensions.

Verified on the final release build (RTX 3060 Ti, OpenGL 4.6.0 NVIDIA 616.56):

- CPU build: 2/2 tests pass (`validation` 17.87 s, `engine_operations` 7.41 s). CUDA build: 4/4 tests pass (`validation` 18.20 s, `engine_operations` 8.35 s, `cuda_parity` 0.30 s, `cuda_engine_conservation` 12.59 s).
- Engine zero-load parity byte-identical (`3,305,464` bytes, SHA-256 match).
- Drive-only idle trace (`--drive --seconds 5 --threads 10`): max drift `0 m`; idle RPM range after 2 s `856–1038` dropping to ~940–950 steady.
- Desktop 6 s autopilot: 6.13 simulated s, physics `0.9994×`, 60.00 FPS, 1% low 55.1 FPS, frame avg `16.67 ms`, p99 `18.13 ms`, max `18.72 ms`, render CPU `2.49 ms`, 0 starved audio blocks; 12 s run: physics `0.99994×`, 58.99 FPS average (single 99 ms start-up frame), 0 starved blocks, 0 queue drains.
- Final installed 45 s 3D autopilot capture (`out/kinetra_drive.exe`, 10 workers): 45.14 simulated s, one completed lap best/last `34.2904 s`, stayed on track, physics pacing `0.99997×`, 59.98 FPS average, render CPU `2.12 ms`, audio latency `265 ms`, 0 starved blocks, 0 queue drains, 2,676 frames, no error. (1% low `45.6 FPS` / p99 `21.93 ms` because documentation commands ran concurrently on the host during this capture; the short clean run above recorded p99 `18.13 ms`.)
- Four-camera smoke (`scripts/drive3d_smoke.ps1 -Exe out/kinetra_drive.exe -Seconds 5 -Threads 10`, cameras chase/front/orbit/engine): all exit 0, ~60.00–60.02 FPS, physics 0.972–0.980× over short warm-up window, 0 starved blocks, capture BMP/logs generated.
- Posted-key desktop checks: idle hold (`x=-70, y=-45`, speed ~0, `auto_hold=1`), right/left steering signs and yaw direction verified as above; all runs ~60 FPS and 0 starved audio blocks.
- Not yet validated: human listening of the low-RPM idle after the governor change, physical XInput gamepad hardware, long-session drive memory profiling, and measured calibration of provisional vehicle/tire/suspension/driveline/track parameters. No tire thermal/wear or gear-tooth contact model is included.

## Cornering balance / understeer fix (2026-12-17)

Driver feedback reported severe understeer with a maximum corner speed around 50 km/h. On the flat oval's 45 m-radius bends, 50 km/h is only `v^2/r = 4.3 m/s^2` lateral acceleration (~0.44 g), far below the tire's ~1.15 µ capability, so the limit was mostly artificial:

- The previous steering assist capped lateral acceleration at `7 m/s^2`, multiplied tire capacity by only `0.72`, lacked the tire-slip-angle (understeer-gradient) term in its bicycle steering-angle mapping, and started backing steering off at 75% of peak front slip (floor 55%). The autopilot separately targeted only `4.2 m/s^2` in corners.
- Revised defaults: `steeringAssistLimit = 12.0 m/s^2`, `steeringGripMargin = 0.92`, and a new `steeringUndersteerGradient = 0.0020 rad/(m/s^2)` term that adds the front slip angle needed to actually produce the requested lateral acceleration (with input validation `< 0.02`). Front-slip backoff now begins at 95% of peak slip with a 75% floor.
- Balance and stability: default anti-roll stiffness changed from front/rear 12,000/9,000 to 8,000/13,000 N/m so the front roll-stiffness share is close to its 43% weight share and turn-in is more neutral. ESC brake vectoring is reduced to 3,500 N·m max and rear-biased 85% rear / 15% front (previous 70/30), preserving front lateral grip; its desired yaw rate uses the same understeer-gradient effective wheelbase.
- Diagnostics/autopilot: `DriveTelemetry` now exports actual front steer angle, body lateral acceleration, maximum front relaxed slip angle and the current steering lateral limit; the HUD shows `STEER/AY` and `F.SLIP`, and the desktop log records `steer_angle_deg`, `lateral_m_s2`, `lateral_limit_m_s2`, `front_slip_deg`. The autopilot maps pure-pursuit curvature to a desired lateral acceleration divided by the session's current lateral limit (removing the old double scaling) and corners at `9.2 m/s^2`.

Measured results on the final code/build:

- Validation autopilot (7 s from launch): advance `169.96 m`, final speed `74.61 km/h`, lateral acceleration `9.77 m/s^2`, peak lateral acceleration `11.36 m/s^2` at `73.84 km/h`, max track offset `2.25 m`, actual steer angle `4.80 deg`, no off-track, no engine retries. The regression check now requires peak lateral acceleration `> 9.0 m/s^2` (previously the pass criterion had no grip threshold).
- Headless 45 s autopilot (`--drive --autopilot --seconds 45 --threads 10 --trace`): one completed lap in **26.1878 s** (previous checkpoint 34.2904 s, ~24% faster), final speed `74.11 km/h`, `off_track=0`, `barrier_contact=0`. Right/left bends averaged `74.5`/`74.7 km/h` (min ~71, corner-entry max `86.2 km/h`) with max lateral offset `3.33`/`3.81 m` inside the 7 m half-width.
- Installed 45 s desktop autopilot capture (`out/kinetra_drive.exe`, 10 workers): `45.144` simulated s, lap `26.0076 s`, stayed on track (`off_track=0`, `barrier_contact=0`), final speed `73.45 km/h`, `lateral_m_s2=8.69`, `lateral_limit_m_s2=9.43`, `steer_angle_deg=4.41`, `front_slip_deg=2.52`, physics pacing `0.999985×`, 59.99 FPS, 1% low 54.48 FPS, frame avg `16.67 ms`, p99 `18.36 ms`, render CPU `2.37 ms`, 0 starved audio blocks, 0 device-queue drains, 2,673 frames, no error.
- Tests after the change: CPU 2/2 (`validation` 18.34 s, `engine_operations` 7.77 s); CUDA 4/4 (`validation` 18.33 s, `engine_operations` 7.27 s, `cuda_parity` 0.23 s, `cuda_engine_conservation` 10.88 s). Engine zero-load trace remains byte-identical (`3,305,464` bytes, SHA-256 match).
- Context: for a 45 m radius and the provisional semi-slick µ≈1.15 (minus load sensitivity), the steady-state physical cornering limit is about `sqrt(11.3 × 45) × 3.6 ≈ 81 km/h` (~1.15 g); sustained cornering is now ~74–75 km/h and transient entry ~86 km/h, near that limit rather than artificially capped at ~50 km/h. All vehicle/tire/suspension parameters remain provisional uncalibrated estimates.

## Realtime margin, multirate vehicle coupling and audio-thread separation (2026-12-17)

Priority-1 performance/stability work improves headroom without changing engine zero-load physics:

- **Engine hot-path cleanup (byte-identical):** `wrap()` takes an exact in-range shortcut for `|angle| < period` (the engine's phase and valve-lift call sites all satisfy this; `std::fmod` is unchanged for general inputs), saving 32 modulo reductions per engine stage. `Engine::stage` caches each cylinder's wrapped phase between the boundary-coupling and thermodynamic passes instead of recomputing it. Detailed per-phase `Clock::now` profiling is no longer forced on by `DriveSession`; `DriveOptions::engineProfiling` defaults false and `kinetra_cli --drive --profile` enables the `engine_profile` breakdown for diagnostics.
- **Multirate vehicle integration:** `DriveSession` now advances the 14-DOF `Vehicle` at a configurable maximum interval `DriveOptions::vehicleStep` (default `0.00005 s`, i.e. 20 kHz; validation requires `1/30000..0.005 s`) while the engine/CFD still adapts at ~86 kHz in drive mode (~11.6 µs average step). Wheel drive torque and reflected inertia are averaged over each vehicle interval; steering, ESC, transmission, clutch and audio callbacks remain at engine cadence. This removes ~77% of redundant 14-DOF tire/suspension evaluations from the physics thread.
- **Fidelity check of multirate coupling:** against the previous single-rate 86 kHz vehicle integration, validation launch speed is `76.10 km/h` vs `77.27 km/h` (-1.5%), launch RPM `4778.5` vs `4856.6`, manual steering yaw change `0.4623 rad` vs `0.4597 rad`, braking minimum RPM `798.3` vs `808.8` (still above the `>780` regression threshold), and the 45 s autopilot lap is `26.0276 s` vs `26.1878 s` (+0.6%), max lateral offset `2.50 m`, `off_track=0`. The small difference is the expected explicit-Euler integration error at 20 kHz; engine zero-load trace parity is unaffected.
- **Desktop audio decoupling:** `kinetra_drive.exe` now feeds monotonic `EngineState` records through a lock-free 8,192-entry SPSC ring to a dedicated audio thread, which owns `Acoustics::update` and pushes PCM into the existing `AudioQueue`. The physics thread no longer runs acoustic filtering/convolution on its critical path; state order is preserved exactly.

Measured on this host (i5-12600K, RTX 3060 Ti, OpenGL 4.6 NVIDIA 616.56):

- Headless `kinetra_cli --drive --autopilot --seconds 45 --threads 10`: `45 s` in `34.90 s` wall = **1.289× real-time** (previous checkpoint measured ~1.106×); one completed lap `26.0276 s`, final speed `74.30 km/h`, `off_track=0`, max lateral offset `2.50 m`, engine `steps=4,011,280`, `retries=0`, `first_order_steps=0`. 12 s runs measured `1.305×` (repeated 50 µs runs; previous ~1.14×).
- Headless with `--audio` (2 s): audio synthesis `0.118 s` on the calling thread, `real_time_factor=1.216×`; `audio_frames=96,000`, peak `0.461`, 0 clipped frames.
- Release desktop 12 s autopilot (`build/release/kinetra_drive.exe`, async audio, 20 kHz vehicle): simulated `12.12 s`, physics pacing `0.99999×`, 59.98 FPS, frame avg `16.67 ms`, p99 `22.03 ms`, render CPU `2.33 ms`, audio latency `251.5 ms`, 0 starved audio blocks, 0 device-queue drains, no error. Earlier synchronous audio under host contention produced starved blocks; decoupling removes synthesis cost from the physics critical path.
- Engine zero-load trace remains byte-identical (`3,305,464` bytes, SHA-256 match) for CPU and CUDA builds.
- Tests: CPU 2/2 (`validation` ~15.8 s, `engine_operations` ~6.7 s); CUDA 4/4 (`validation` 15.76 s, `engine_operations` 6.60 s, `cuda_parity` 0.19 s, `cuda_engine_conservation` 9.21 s).

## Declarative drive presets (2026-12-18)

Priority-2 added `include/kinetra/presets.hpp` / `src/presets.cpp` with a dependency-free JSON parser and validated `DrivePreset { VehicleConfig, DrivelineConfig, TrackConfig }`:

- Sections: `vehicle` (mass, inertias, CG geometry, steering/brake/aero parameters), `tire` (radius, peak friction/slip, Magic-Formula shape, load sensitivity, relaxation, rolling resistance, camber), `suspension` (unsprung mass, spring/damper/ARB rates, tire vertical rates, travel/stops, kinematic camber/bump steer), `driveline` (`layout` `awd`/`rwd`/`fwd`, exactly six `gear_ratios`, ratios, efficiency, clutch, inertias, brake torque, torque share and centre/front/rear LSD stiffness/capacities) and `track` (width, surface/off-track grip, barrier run-off, optional explicit centerline as `[x_m,y_m,z_m,banking_rad]` rows or objects; omitted centerline retains the default 45 m-radius oval).
- Partial objects override only supplied fields; unknown keys, wrong JSON types, malformed JSON, non-six gear arrays, invalid layout names, degenerate/zero-area centerlines and all existing config range checks (`VehicleConfig::validate`, `TireConfig::validate`, `DrivelineConfig::validate`, `TrackConfig::validate`) are rejected with explicit errors. `configs/r8-oval.json` is the generated full default preset (140 centerline points, 7,908-byte self-contained file). `kinetra_cli --write-preset FILE` exports defaults or an edited preset.
- Integration: `kinetra_cli --drive/--autopilot --preset FILE` and `kinetra_drive.exe --preset FILE` build the `DriveSession` from the preset; the desktop renderer/track geometry uses the same preset track so custom centerlines/banking/width are drawn and simulated consistently. Default runs without `--preset` are unchanged.
- Validation coverage added in `validation.cpp`: default round-trip through generated JSON (mass, tire, ARB, driveline layout/gears, track width/centerline count), partial override with RWD layout/custom centerline, on-disk `configs/r8-oval.json` load, and rejection of unknown keys, wrong types, negative mass, invalid layout, wrong gear count, zero tire friction, degenerate track, malformed JSON and trailing commas. CLI trace parity test: default run and `--preset configs/r8-oval.json` produced byte-identical 2 s drive traces (`preset_trace_parity=True`).
- Tests after preset change: CPU 2/2 (`validation` 15.93 s, `engine_operations` 6.72 s); CUDA 4/4 (`validation` 15.72 s, `engine_operations` 6.67 s, `cuda_parity` 0.18 s, `cuda_engine_conservation` 9.45 s); preset file centerline metric 140 points. Desktop smoke with `--preset configs/r8-oval.json --autopilot --seconds 3 --camera chase`: exit 0, `simulated_s=3.146`, physics `0.99989×`, 60.27 FPS, 0 starved audio blocks, no error, capture BMP produced. CPU/CUDA zero-load engine traces remain byte-identical.

## Vehicle-dynamics calibration checks and regression tests (2026-12-18)

Priority-3 added analytical/friction-limit regression checks and documented the provisional calibration targets. No engine internals were changed; zero-load trace parity remains byte-identical.

New validation metrics/checks (`Vehicle` and `DriveSession`):

- **Layout and ride frequencies:** front static weight share `0.43019` (43.0/57.0 mid-engine split, matching the R8-class target), quarter-car ride frequencies `2.106 Hz` front and `1.990 Hz` rear (plausible sporty road-car range).
- **Cornering friction limit and symmetry:** with steering `0.15` and `300 N·m` drive torque at 20 m/s, steady lateral acceleration is `11.02 m/s²` = **`1.123 g`**, which is `97.7%` of the provisional `1.15` peak-friction coefficient; the test now requires `0.85..1.05 × µ` (previously it checked only the sign). Left/right yaw-rate and lateral-acceleration symmetry error is `1.61e-14`.
- **Braking distance:** full ABS-free braking from 20 m/s stops in **`20.27 m`** (mean deceleration `≈9.87 m/s² = 1.006 g`); the regression requires a finite stop between 3 and 30 m, in addition to wheel/brake actuation and attitude.
- **Timestep convergence:** the same 0.5 s cornering maneuver at 1 ms and 0.25 ms gives relative lateral-acceleration error `2.23e-4` and yaw-rate error `2.54e-4`; the regression requires `<2%` lateral and `<3%` yaw.
- **Aerodynamic downforce:** at 30 m/s with `downforceArea = 1.2 m²` and zero drag, settled tire normal-load sum agrees with `m g + 0.5 ρ Cl A v²` (`661.51 N` downforce) to `6.21e-7` relative error; the check requires `<1%` and `>500 N`.
- **Multirate configuration validation:** `DriveOptions::vehicleStep = 0` is rejected with `std::invalid_argument`; the documented default is `50 µs` (20 kHz) with the convergence/fidelity data recorded in the realtime section above.
- **Calibration status:** weight distribution and ride frequencies are physically plausible; lateral grip `1.12 g` corresponds to track-biased semi-slick assumptions (a stock R8 on road tires is nearer ~1.0 g); braking/deceleration is friction-bound. Tyre peak friction/slip curves, Magic-Formula shape coefficients, suspension damping/ARB split, driveline losses/LSD capacities, aero coefficients and the flat oval geometry remain provisional estimates because no measured vehicle, tire, aero or suspension datasets are available in the repository. Tire thermal/wear/pressure dynamics and gear-tooth contact remain outside the reduced-order model. 0–100 km/h calibration and human feel/listening evaluation are still open measurement tasks.

## Extended CLI telemetry, deterministic replay and best-lap ghost (2026-12-18)

Priority-4 adds `include/kinetra/replay.hpp` / `src/replay.cpp` and CLI/desktop integration:

- **Extended drive trace:** `kinetra_cli --drive` now writes **53 columns** (original 41 columns unchanged first): appended `steer_angle_deg`, `lateral_m_s2`, `lateral_limit_m_s2`, `front_slip_deg`, `slip_ratio_fl/fr/rl/rr` and `lateral_force_fl/fr/rl/rr`. 2 s verification row has 53 fields and finite values (e.g. front slip ~0, lateral force 0 on straight launch).
- **Deterministic replay (`replay.hpp/cpp`):** fixed-step CSV format `kinetra_replay_v1` stores per-frame `time_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition` with 17-digit round-trip precision. Parser validates magic/header, column count, contiguous timestamps from zero, positive finite dt, finite in-range inputs and 0/1 booleans. CLI `--record-replay FILE` records every 5 ms frame; `--play-replay FILE` applies frames without `--autopilot`. Verification: 2 s autopilot record (`400` frames) played back produced a byte-identical 53-column trace (`replay_trace_parity=True`, SHA-256 match) and identical final state/RPM/position. Replay rejects malformed files, out-of-range inputs and nonpositive dt in unit tests.
- **Best-lap ghost (`LapGhost`, `LapGhostRecorder`):** CSV format `kinetra_ghost_v1` stores best lap time and 20 Hz samples (`time_s,lap_time_s,x_m,y_m,yaw_rad,speed_m_s,lateral_m_s2`); `LapTimer::seedBestLap` and `DriveOptions::seededBestLap` carry the best time across sessions/resets. `--ghost FILE` in both CLI and desktop loads an existing ghost (if present), seeds `best_lap_s`, records the current lap and writes updates only when a faster lap completes. Parser validates positive lap time, ordered finite samples within the lap and rejects malformed/zero-lap/unordered files. Validation: synthetic replay/ghost round-trip and rejection cases, seeded `LapTimer`/session best test.
- **Verified ghost workflow:** a 32 s headless autopilot run (`1.278×` real-time, 0 off-track) completed a `26.0276 s` lap and wrote `captures/ghost-test.csv` with `521` samples (62,086 bytes); a subsequent 2 s run with `--ghost` reported `best_lap_s=26.02755731` with `laps=0` (seeded persistence) and kept the loaded ghost. Desktop 3 s run with `--preset configs/r8-oval.json --ghost captures/ghost-test.csv`: exit 0, physics `0.99955×`, `best_lap_s=26.0275573`, 0 starved audio blocks, no error.
- **Tests:** CPU 2/2 (`validation` 16.07 s, `engine_operations` 6.63 s); CUDA 4/4 (`validation` 15.96 s, `engine_operations` 6.77 s, `cuda_parity` 0.18 s, `cuda_engine_conservation` 9.47 s) after replay/ghost additions. Zero-load engine trace parity unchanged (byte-identical CPU/CUDA).

## HUD, track map and ghost overlay polish (2026-12-18)

Priority-5 presentation additions:

- **Tach/shift-light strip:** top-center 22-segment RPM strip (teal through 13 segments, amber to 18, red above; scale 8250 RPM) with large gear label, RPM readout, blinking red shift-up marker and `SHIFT UP` text above 7000 RPM, plus a `GHOST` badge when a best-lap ghost is loaded.
- **Track minimap:** precomputed aspect-preserving normalized centerline polyline (from the active preset track) drawn in a lower-left HUD card with dark outline, bright track line, start-line square and live amber/white car dot. Works for custom `--preset` tracks/centerlines and banking geometry.
- **Visual ghost vehicle:** loaded `--ghost` sample path is interpolated by current `lapTime` (shortest-arc yaw interpolation, surface height from the active track), and drawn as a translucent cyan exposed-frame ghost (floor, bulkheads, engine mass, rails, roll hoops, four wheels) with proper depth blending and no shadow pass. The ghost disappears after the stored lap time.
- **Preset-consistent renderer:** `Renderer` now receives the active preset `VehicleConfig` (wheel radius, CG, track width for shadow/ghost/car dynamic parts) and `TrackConfig` shared with the session, fixing the previous default-config-only visual assumption for custom presets.
- **Performance/render verification:** 4 s desktop capture with `--preset configs/r8-oval.json --ghost captures/ghost-test.csv --autopilot --camera chase`: exit 0, simulated `4.118 s`, seeded `best_lap_s=26.0275573`, physics `0.99972×`, 60.26 FPS, frame avg `16.60 ms`, p99 `23.22 ms` (host contention), render CPU `2.64 ms` (was ~2.37 ms before HUD map/tach/ghost), geometry build `1.84 ms`, HUD `0.26 ms`, scene `0.11 ms`, 0 starved audio blocks, no error, BMP captured. Four-camera smoke (`scripts/drive3d_smoke.ps1 -Exe build/release/kinetra_drive.exe -Seconds 5 -Threads 10`, chase/front/orbit/engine): all exit 0, `ok=True`, 59.98–60.02 FPS, physics `0.9992–1.000×`, 0 starved blocks, logs/BMPs produced. CPU tests 2/2 (`validation` 15.91 s, `engine_operations` 6.82 s); CUDA 4/4 (`validation` 16.03 s, `engine_operations` 6.76 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.18 s); CPU/CUDA zero-load trace byte-identical.

## Final installed verification and 120 s long run (2026-12-18)

Final release install (`scripts/build.ps1 -Cuda -Install`, CUDA-enabled `out/`):

- **Installed 45 s autopilot with preset/ghost** (`out/kinetra_drive.exe --config configs/v8.json --preset configs/r8-oval.json --ghost captures/ghost-final.csv --autopilot --seconds 45 --threads 10 --capture captures/final-lap.bmp --log captures/final-lap.txt`): exit 0; `simulated_s=45.126`; one completed standing-start lap `26.0273 s`; final speed `73.78 km/h`, 3rd gear; `off_track=0`, `barrier_contact=0`; physics pacing `1.000000×`; 60.00 FPS average; frame avg `16.667 ms`, p99 `22.21 ms`, 1% low `45.0 FPS` under background host activity; render CPU `2.26 ms`; HUD `0.097 ms`; 0 starved audio blocks; 0 device-queue drains; 2,683 frames; OpenGL 4.6 NVIDIA 616.56; no error. Ghost file saved (`59,916` bytes, first lap `26.0273 s`).
- **Installed 5 s ghost overlay/seed check**: exit 0; `simulated_s=5.138`; `best_lap_s=26.0273206` carried from file; physics `1.000×`; 60.02 FPS; render CPU `2.64 ms`; HUD `0.260 ms`; 0 starved audio blocks; no error; `captures/final-ghost.bmp` produced.
- **Installed four-camera smoke** (`scripts/drive3d_smoke.ps1 -Exe out/kinetra_drive.exe -OutputDirectory captures/final-smoke -Seconds 5 -Threads 10`): chase/front/orbit/engine all exit 0 and `ok=True`; 59.92–60.00 FPS; physics `0.9998–1.000×`; 0 starved audio blocks; logs and BMPs produced.
- **120 s long run** (`out/kinetra_drive.exe --config configs/v8.json --preset configs/r8-oval.json --ghost captures/ghost-final.csv --autopilot --seconds 120 --threads 10 --log captures/long120.txt`): exit 0 in 120.2 s wall; `simulated_s=120.140`; `laps=4`; best flying lap **`23.9066 s`** (last `24.0268 s`; ghost file updated to `23.9066 s`, `59,925` bytes); `off_track=0`, `barrier_contact=0`; physics `0.999999×`; 59.99 FPS avg; 1% low `49.38 FPS`; frame avg `16.67 ms`, p99 `20.25 ms`; render CPU `2.15 ms`; HUD `0.118 ms`; 7,183 frames; 0 starved audio blocks; 0 device-queue drains; no error. Memory/handle samples (10 s intervals): working set `105.8 MiB` at 10–20 s, rising to `115.0 MiB` at 40 s, then fluctuating `111.6–115.2 MiB` through 110 s; private bytes `164.6 MiB` at 10–20 s, `181.5 MiB` at 40 s, then `177.4–182.9 MiB` plateau; handles `432` at 10 s and `430` at 100–110 s (no monotonic leak over the run; initial renderer/audio/session growth settles).
- **Final test totals:** CPU 2/2 (`validation` 15.91 s, `engine_operations` 6.82 s); CUDA 4/4 (`validation` 16.03 s, `engine_operations` 6.76 s, `cuda_parity` 0.16 s, `cuda_engine_conservation` 9.18 s); engine zero-load trace byte-identical (`3,305,464` bytes, SHA-256 match) for CPU/CUDA. All priority backlog items 1–6 are implemented and committed in green checkpoints.
- **Remaining limitations/next measurements:** physical XInput gamepad hardware test; measured R8/tire/aero/suspension/driveline data for calibration and 0–100 km/h validation; human listening/feel evaluation (especially low-RPM idle after governor change); tire thermal/wear/pressure modeling; gear-tooth contact; kerb geometry physics and AI opponent; ghost overlay currently loads the file at desktop startup rather than hot-reloading a newly saved best during the same run.

## Forza-style steering, Ackermann, sport shifting and reverse gear (2026-12-18)

This checkpoint implements the requested Forza-like steering direction, Ackermann front-axle geometry, sportier automatic shifting and direct reverse gear:

- **Speed-sensitive + yaw-rate-target steering:** `DriveOptions` keeps the speed-sensitive feedforward bicycle angle with understeer-gradient compensation and adds `steeringYawRateAssist=true` (PI trim gains `steeringYawRateGain=0.12`, `steeringYawIntegralGain=0.25`, trim limit `steeringYawTrimLimit=0.10 rad`, anti-windup). Driver input maps to a yaw-rate target bounded by kinematic full-lock response and available lateral grip; the trim adds front steering angle under understeer and automatically countersteers when actual yaw exceeds the target. `steeringSmoothing` default is `0.06 s`. `DriveTelemetry` exports `yawRateTarget` and `steeringTrim`. Keyboard ramp is now 0.30 s build / 0.18 s return. Manual left-steer validation measured yaw target `0.5795 rad/s`, actual `0.6453 rad/s`, trim `+0.389°`, physical wheel angle `7.875°` at speed (well below low-speed full lock). Autopilot stays centered with max lateral offset `0.496 m`, peak lateral `11.084 m/s²`, advance `172.96 m`, final `73.80 km/h`, 0 off-track, 0 engine retries.
- **Ackermann geometry:** `Vehicle` splits the bicycle steering demand into left/right front wheel angles (`cot(outer) − cot(inner) = track/wheelbase`), stores per-wheel `VehicleState::wheelSteerAngle` and keeps bump steer added per wheel. Validation at half steering input: left/right front angles `17.1595° / 14.5607°` (inner > outer), geometry residual `1.55e-15`; right-turn mirror matches and geometry residual <`1e-9`. Cornering regression after Ackermann: `1.119 g` lateral (`97.3%` of µ = 1.15), left/right symmetry error `1.08e-14`, braking/downforce/timestep tests pass.
- **Sport shift schedule:** defaults `shiftTime=0.08 s`, `sportShift=true` (`sportUpshiftRpm=7400`, `sportDownshiftRpm=3200`, `revMatchBlipGain=0.0015`). Upshift threshold sweeps from 4800 RPM at light throttle (15%) to 7400 RPM at full throttle; braking downshifts select the lowest safe gear up to 6200 RPM (`downshiftCandidate`), plus kickdown for throttle >0.65 and RPM <3500; downshifts receive a throttle blip during and for 0.14 s after the shift, while upshifts use a shorter 0.12 s rev-cut. Validation: 0.85-throttle launch requested the 1→2 upshift at **6950.4 RPM**, reached `78.50 km/h` in 2nd gear, manual shift/timer and braking-min-RPM (>780) tests pass, autopilot no off-track/retries. `sportShift=false` retains the previous comfort thresholds for comparison.
- **Reverse gear R:** `DriverInput::reverse` requests gear `-1` directly near standstill (≤1.5 m/s); desktop maps **R** to reverse, **Backspace** to reset (gamepad D-pad down reverse, Y reset), while one downshift press from 1st at standstill also selects R and one upshift from R selects 1st. Validation: direct request engaged `gear=-1`; 0.6 throttle produced `33.26 km/h` reverse speed (`vx=-9.24 m/s`, displacement `-5.27 m`); braking stopped the car; upshift from R selected 1st and forward speed reached `30.50 km/h`; reverse request while moving forward was rejected. Posted-key desktop test (R then W) exited 0 with `gear=-1`, `40.17 km/h`, `x=-108.9 m`, `y=-45`, no error. Reverse gear state also added to desktop HUD as `R`.
- **Replay compatibility:** replay CSV now has 12 columns with `reverse` appended; parser accepts legacy 11-column files (reverse false) and new files; 2 s autopilot record/playback remains byte-identical (`replay_trace_parity=True`, SHA-256 match).
- **Verification:** CPU 2/2 (`validation` 20.17 s, `engine_operations` 7.25 s); CUDA 4/4 (`validation` 19.81 s, `engine_operations` 7.32 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 8.89 s); CPU/CUDA zero-load engine trace byte-identical. Installed CUDA 45 s preset/ghost autopilot run: exit 0, 45.115 simulated s, standing lap `25.4271 s`, physics `0.999998×`, 60.02 FPS, render CPU `2.18 ms`, HUD `0.151 ms`, 0 starved blocks/0 drains, no error. Installed four-camera smoke: all exit 0/`ok=True`, 59.96–60.07 FPS, physics `0.9999–1.000×`, 0 underruns, no errors.

## Steering freedom, grass handling, skid marks and tire squeal (2026-12-18)

This checkpoint responds to the feedback that steering felt too restricted, keyboard tapping was unresponsive and grass steering barely worked, and adds visual skid marks plus squealing-tire audio:

- **Steering not collapsed by surface grip:** `DriveSession` now computes steering authority from the nominal tire capability (`surfaceGrip=1.0`) for the speed-sensitive wheel-angle limit, longitudinal reserve and yaw-rate target; actual low-grip surface still limits tire force but off-track grass no longer shrinks front wheel lock to a fraction. Default yaw trim limit is raised from `0.10` to `0.14 rad`, `steeringSmoothing` is `0.04 s`, and the front-slip backoff is bypassed while yaw-rate assist is enabled so sliding/grass does not cut the available lock. Keyboard steering response is faster: **0.14 s build / 0.09 s return** (was 0.30/0.18 s) so taps produce immediate corrections. Desktop posted-key reverse test and all existing controls remain intact.
- **Grass steering measured:** 5 s CLI replay on a 1 m-wide track preset (leaves track at `t=3.025 s`) still rotated from `0°` yaw at `t=2.6 s` (`65.27 km/h`) to **`64.79°` yaw** at `t=5.0 s` (`53.37 km/h`, `steer_angle=15.99°`, `off_track=1`), confirming the car can turn on grass instead of losing steering.
- **Skid marks:** `Renderer` maintains a bounded persistent vertex buffer (ring-capped at ~18k vertices) of dark translucent asphalt ribbons for each wheel when on-track and slipping (`|slipRatio|>0.22`, `|slipAngle|>0.17`, or combined threshold); segments connect previous/current contact points with tire-width quads, follow banking/elevation plane height, are drawn unlit/blended above the road, and reset on teleport/large jumps. Log exposes `skid_vertices`. Posted-key W+A+Space handbrake run: exit 0, `skid_vertices=3426`, 60.02 FPS, physics 1.000×, 0 starved blocks, no error. Installed 45 s autopilot run generated `skid_vertices=324` (no off-track), evidencing autonomous tire slide marks too.
- **Squealing tires:** core `TireAudio` (`audio.hpp`/`audio.cpp`) adds a renderer-independent procedural squeal layer: dual/triple modulated 760–1350 Hz tones plus stereo noise, 35 ms attack/85 ms release envelope, excitation from per-wheel relaxed slip ratio/angle and road speed (`tireSquealExcitation`), mixed into both desktop audio-thread packets and CLI `--drive --audio`. Unit test: normal-grip slip excitation `0`, sliding excitation `1`, low-speed `0.0625`, full-slip RMS `0.0482`, peak `0.1948` (bounded `<0.35`), silent when no slip and decays after slip ends. CLI 5 s grass replay with `--audio`: 240,000 frames, combined peak `0.515`, RMS `0.156`, `clipped_frames=0`, real-time factor `1.129×`. Desktop 45 s run with audio-thread tire synthesis: 0 starved blocks, 0 device-queue drains, no error.
- **Verification totals after changes:** CPU 2/2 (`validation` 19.65 s, `engine_operations` 7.21 s); CUDA 4/4 (`validation` 19.93 s, `engine_operations` 7.29 s, `cuda_parity` 0.20 s, `cuda_engine_conservation` 9.48 s); CPU/CUDA zero-load trace byte-identical. Installed 45 s preset/ghost autopilot: 45.115 simulated s, lap `25.4470 s`, physics `1.000×`, 59.96 FPS, render CPU `2.39 ms`, HUD `0.276 ms`, `skid_vertices=324`, 0 starved/0 drains, no error. Installed four-camera smoke: all exit 0/`ok=True`, 59.91–60.01 FPS, physics `0.9999–1.000×`, 0 underruns, no errors.

## Drag-strip preset and 0–200 km/h acceleration run (2026-12-18)

- **Drag-strip preset:** added `configs/r8-drag.json` with the same validated R8-class vehicle, tire, suspension and driveline sections as the default preset plus an explicit flat drag-strip track centerline (192 points, 8,799 bytes): 1500 m outbound straight heading +x from the start line at `(0,0)`, 14 m width, 12 m barrier run-off, 60 m-radius return bends and a parallel 1500 m return lane 120 m away. The installed copy is `out/configs/r8-drag.json`.
- **25 s full-throttle replay:** `out/kinetra_cli.exe --config configs/v8.json --drive --preset configs/r8-drag.json --play-replay captures/drag-replay-25s.csv --trace captures/drag-trace.csv --threads 10` exited 0, advanced 25 s at `1.071×` real-time (`0` retries, `0` first-order steps), reached `259.64 km/h` in 5th gear at `x=1214.82 m`, and stayed straight/on-track (`off_track=0`).
- **0–200 km/h measurement:** from the 53-column trace: 0–50 km/h `1.920 s` / `12.09 m`, 0–100 `4.270 s` / `61.95 m` (2nd gear, 6275 RPM), 0–150 `7.855 s` / `188.11 m` (3rd, 6624 RPM), and **0–200 `13.275 s` / `454.34 m`** (200.011 km/h, 4th gear, 6873 RPM). The 0–200 trace has `max |lateral_m| = 0` and `0` off-track rows.
- **0–200 audio recording:** replay `captures/drag-replay-0-200.csv` (2,655 frames at 5 ms) with `--audio` produced `637,200` frames (`13.275 s`), combined peak `0.4659`, RMS `0.1451`, `0` clipped frames, final `200.011 km/h`, `0` off-track. Converted to AAC M4A (`44.1 kHz` stereo, `160 kbit/s`, `269,221` bytes) and uploaded with the WAV to the FileBrowser share folder alongside the updated six-file zip; public download hashes match local files.
- **Desktop/installed checks:** `out/kinetra_drive.exe --preset configs/r8-drag.json --autopilot --seconds 3` exited 0, `simulated_s=3.147`, `x=33.36 m`, `y=0`, `yaw=0`, `off_track=0`, `barrier_contact=0`, 60.36 FPS, physics `1.000×`, 0 starved blocks/drains, no error. Installed 45 s oval autopilot run after the change exited 0: `simulated_s=45.132`, lap `25.4670 s`, `off_track=0`, physics `0.999986×`, 59.99 FPS, 0 starved blocks/drains, `skid_vertices=330`, no error. CPU 2/2 (`validation` 20.08 s, `engine_operations` 7.23 s); CUDA 4/4 (`validation` 20.08 s, `engine_operations` 7.04 s, `cuda_parity` 0.17 s, `cuda_engine_conservation` 8.84 s).
