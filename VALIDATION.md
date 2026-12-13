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

The energy ledger measures the gas domain. Shaft friction and starter work appear in the mechanical equations. The coupling uses a short explicit step and a reduced-order mixed junction without a resolved transverse momentum field. It needs comparison against real port-pressure measurements for detailed blowdown, overlap and pumping validation.

## Dynamometer

Use the full-load sweep and `scripts/dyno_report.py` for binned shaft torque, shaft power, manifold pressure and exhaust temperature. Bins represent transient load-sweep averages with at least 40 measured points. Audi's publication lists 430 N·m at 4,500–6,000 RPM and 309 kW at 7,800 RPM. The engine is inspired by the early R8. Its current high-speed cylinder filling underpredicts published power. [Audi technical data](https://www.ausmotive.com/downloads/Audi/R8-tech-data.pdf).

The original uncalibrated setup produced about 396 N·m at 4,500 RPM, 323 N·m at 6,000 RPM and 200 kW near 7,800 RPM. The calibration varied runner geometry and valve events. The selected candidate uses 198 mm intake runners, 340 mm exhaust primaries and the flattened valve lift profiles in `configs/v8.json`. Its 6.7 s development sweep gave 448 N·m at 4,500 RPM, 389 N·m at 6,000 RPM and 263 kW in the 7,750 RPM band. The published figures imply deviations of approximately +4%, −9% and −15%, respectively. The cam event phasing and prototype manifold dimensions remain model assumptions. [Audi service training on the related high-revving 4.2 FSI](https://doczz.net/doc/2210488/ssp377-audi-4.2-litre-v8-fsi-engine).

At 30% pedal, the partial-load recording averaged approximately 388 N·m and 81.6 kPa manifold pressure in the 3,000 RPM band, and 321 N·m and 74.6 kPa in the 3,500 RPM band. These are transient simulator results from the virtual brake sweep.

## Loaded V8 mesh sensitivity

The same configuration and full-load input were run with 20 mm and 10 mm cell sizes. Both runs integrated 7.6 s of physical time. The table uses the 6.8–7.6 s high-speed hold, with trapped charge sampled immediately before cylinder 1 ignition.

| Quantity | 20 mm | 10 mm |
|---|---:|---:|
| Mean engine speed, RPM | 8,036.37 | 8,038.72 |
| Mean shaft power, kW | 263.66 | 264.37 |
| Fresh charge per cylinder 1 cycle, mg | 399.90 | 400.96 |
| Residual gas per cylinder 1 cycle, mg | 29.87 | 29.69 |
| Mean plenum pressure, kPa absolute | 98.67 | 98.65 |
| Mean collector pressure, kPa absolute | 126.81 | 126.80 |

The nominal 7,750 RPM sweep bin increased from 263.17 to 263.88 kW. The measured changes in fresh charge and power were below 0.3% on this setup. Fresh charge in the high-speed hold was approximately 64% of the mass in one swept volume filled at the configured ambient density. Grid refinement by itself leaves almost the entire rated-power discrepancy to investigate in breathing, thermal assumptions and calibration. This two-mesh comparison measures sensitivity of this operating point. The analytical propagation and shock tests provide independent solver accuracy and convergence evidence.

## Cam timing sensitivity

The following trial configurations shifted the opening and closing event of one cam together. Valve lift, opening duration and the 20 mm network were held fixed. The operating protocol was the 7.6 s full-load sweep.

| Static cam shift | Torque at 4,500 RPM, N·m | Torque at 6,000 RPM, N·m | Power near 7,750 RPM, kW |
|---|---:|---:|---:|
| Current fixed timing | 448.4 | 389.3 | 263.2 |
| Intake advanced by 12 crank degrees | 414.3 | 352.5 | 235.6 |
| Intake retarded by 12 crank degrees | 458.7 | 407.1 | 278.0 |
| Exhaust advanced by 10 crank degrees | 428.6 | 361.2 | 230.5 |

Intake retard improved the high-speed result by approximately 14.9 kW in this prototype sweep and increased the existing torque bias near 4,500 RPM. This supports investigating load- and speed-dependent phasing in the gas-exchange model. [BYH camshaft adjusters](https://charm.li/Audi/2009/R8%20Quattro%20Coupe%20%28423%29%20V8-4.2L%20%28BYH%29/Repair%20and%20Diagnosis/Powertrain%20Management/Computers%20and%20Control%20Systems/Locations/).
