# Benchmarks

## Real-time drive performance checkpoint (2026-12-20)

The target host is the i5-12600K / RTX 3060 Ti with MSVC 19.44 Release, runtime AVX2, CUDA-enabled build, 400-cell V8 twin-intake constant-gas preset, default runner audio at 48 kHz, and the 1434×869 high-quality OpenGL viewport. All performance runs were sequential. The baseline is the installed `9d8a540` release copied into ignored `captures/realtime-p1/baseline/` before changes.

The CPU work retains the same mesh, CFL bound, two RK stages and physical fluxes. Static geometry is packed once into AVX2 columns and each accepted RK stage prepares its next primitive state. Rejected stages invalidate the primitive cache. The engine reuses phase and collector-state calculations, closed-valve coupling bypasses unused cylinder conversion, and the drive controller reuses grip limits between vehicle updates and throttle-dependent shift thresholds within an input chunk. MSVC Release link-time C++ optimization is enabled with the AVX2 object kept separate. The renderer reuses dynamic vertex storage and uploads the opaque moving batch once across both shadow passes and the main scene. The acoustic worker sleeps between state batches instead of polling each accepted step.

Several measured alternatives were rejected during this work. Hard pinning each CFD worker to an individual performance logical processor reduced the six- and eight-worker full-load factors to 0.950× and 0.999× versus baseline 1.046× and 1.049×, so the shared performance-core mask was retained. A 40 ms source-ring target gave 58.27 ms mean estimated queue latency in a 60 s V8 drive, but concealed 16 frames in one block. The subsequent 60 ms target produced 111 underrun blocks in a 120 s eight-worker run and 758 in a 120 s ten-worker run before the final scheduling and buffer changes, despite 1.142× and 1.208× active physics compute factors. The latter had a 251 ms worst-case target lag. These failures motivate measuring long runs, actual live queue health and active compute margin separately from the capped frame rate.

| Uncapped scenario (CPU, 10 workers, standard audio) | Baseline factor | Optimized factor | Optimized wall time |
|---|---:|---:|---:|
| V8 full-load, 8 s, no trace or WAV | 1.10570× | 1.17354× | 6.817 s |
| V8 oval autopilot, 12 s, no trace or WAV | 1.07339× | 1.13384× | 10.583 s |

Both optimized uncapped cases completed with zero positivity retries, first-order fallbacks and PCM clipping. The measured 10-worker factors have 17.4% and 13.4% uncapped margin above real time. For context the 8-worker preliminary build measured 1.08973× and 1.05794× on the same scenarios. Performance varies with host scheduling and operating point.

| High-quality desktop oval autopilot | Baseline (60 s, 8 workers) | Optimized (120 s, 10 workers, 80 ms ring) |
|---|---:|---:|
| Simulated duration | 60.127 s | 120.064 s |
| Paced physics factor | 1.00000× | 0.99982× |
| Active physics compute factor | unavailable | 1.23297× |
| Worst target lag | unavailable | 41.33 ms |
| Render FPS / 1% low | 60.00 / 53.12 | 59.98 / 55.33 |
| CPU render average / GPU frame average | 3.91 / 6.28 ms | 3.02 / 4.58 ms |
| Final estimated software latency | 226.08 ms | 106.67 ms |
| Sampled mean / minimum / maximum estimated software latency | unavailable | 105.27 / 75.02 / 112.02 ms |
| Underrun blocks / device drains | 0 / 0 | 0 / 0 |
| Late live frames skipped | unavailable | 0 |
| Audio-state queue full waits / peak batches | unavailable | 0 / 2 |

The optimized 120 s drive completed five laps, remained on-track and logged no renderer fallback or error. Audio synthesis and rendering used the efficiency-core mask. The live physics worker and its CFD group used above-normal priority on the performance cores. The desktop compute factor divides integrated physical time by active simulation-chunk wall time, including audio-state submission, cycle averaging and backpressure, while excluding pacing sleeps and telemetry publication. The 60 s baseline was log-only and the 120 s run included a final viewport capture. Different worker counts, run durations and scheduling policies are stated to make the comparison reproducible and interpretable.

Run the measured acceptance workload with `./scripts/realtime_benchmark.ps1 -Bin out -Output captures/realtime-p1/reproduce -Threads 10 -AudioRingMs 80 -Seconds 120`. It requires each headless factor ≥1.05, desktop paced factor ≥0.98, desktop compute factor ≥1.05, ≥55 FPS, zero solver retries/fallbacks, zero device underrun blocks/drains/late frames and a sampled maximum software queue latency ≤120 ms. These are host regression gates. The 2× physics-headroom target remains open.

## Test system

Intel Core i5-12600K and NVIDIA GeForce RTX 3060 Ti with driver 616.56. Windows x64, MSVC 19.44 Release, runtime AVX2, CUDA 13.0. Benchmarks report simulated seconds per wall second independently of frame rate. A cell update includes both SSP-RK2 stages.

## Standalone pipe sweep

Run `out/kinetra_bench.exe --cuda --steps 256`. Each workload uses one periodic pipe, 20 mm cells and a fixed 18 µs step. CPU uses one worker. CUDA stages remain on the device and use batches of up to 32 timesteps per graph. The launch, final synchronization and field download are included in wall time. This sweep is separate from the coupled V8.

| Cells | CPU M cell updates/s | CUDA M cell updates/s | CPU real-time factor | CUDA real-time factor | Max pressure delta Pa |
|---:|---:|---:|---:|---:|---:|
| 500 | 24.61 | 7.56 | 0.886 | 0.272 | 9.60e-10 |
| 1,000 | 24.38 | 15.61 | 0.439 | 0.281 | 1.28e-9 |
| 2,000 | 25.82 | 31.89 | 0.232 | 0.287 | 1.60e-9 |
| 5,000 | 23.77 | 44.77 | 0.086 | 0.161 | 5.32e-8 |
| 10,000 | 24.18 | 57.67 | 0.044 | 0.104 | 5.32e-8 |
| 50,000 | 21.95 | 83.10 | 0.008 | 0.030 | 8.83e-8 |
| 100,000 | 19.25 | 86.14 | 0.003 | 0.016 | 1.41e-7 |

At 100,000 cells, the recorded CUDA event span was 296.48 ms over the graph workload, upload was 0.006 ms and the report plus final field download was 0.164 ms. Host submission took 0.210 ms and the synchronization wait took 296.28 ms. Event spans and wait time overlap. The benchmark reports these timings for every row in CSV. The device event span includes gaps between submitted kernels and provides a workload timing rather than a sum of individual kernel execution durations.

For the small coupled engine, CPU is the desktop default. A 482-cell CUDA cranking run advanced 0.12 s in 0.705 s at 0.170× with a 21.97 µs mean step. At this scale, live port exchange and synchronization dominate. CUDA became faster than the single-worker CPU pipe solver between 1,000 and 2,000 cells in the graph-batched sweep.

A repeat showed substantial session-to-session throughput variation. The 100,000-cell case measured 6.61 M CPU and 48.77 M CUDA cell updates/s on the repeat. Its maximum pressure difference remained 1.41e-7 Pa. Use identical foreground/background scheduling, power settings and workload conditions when comparing optimizations.

## Coupled engine and viewport

The earlier single-intake configuration has 378 pipe cells at nominal 20 mm. Desktop runs used an eight-second wall-time capture, the startup/idle control sequence, 48 kHz stereo output and 256-frame device buffers.

| Run | Simulation throughput | FPS | Audio underrun blocks |
|---|---:|---:|---:|
| Desktop CPU, four workers | 8.005 simulated s in 8 wall s | 58.5 | 0 |
| Desktop CPU, four workers, full-load sweep and high-speed hold | 10.452 simulated s in 12 wall s | 62.0 | 0 |
| Desktop CPU, five workers, full-load sweep and high-speed hold | 10.909 simulated s in 12 wall s | 60.0 | 0 |
| Desktop CPU, six workers, full-load sweep and high-speed hold | 11.104 simulated s in 12 wall s | 57.6 | 0 |
| Desktop CUDA | 0.852 simulated s in 8 wall s | 59.3 | 662 |
| Headless CPU warm idle, four workers | 0.364× in an eight-second simulated run | — | Offline |
| Headless CPU full load, four workers | 0.249× in an eight-second simulated run | — | Offline |

A separate six-second warm-idle recording reached 1.35× with the same CPU worker count. The slower headless runs and faster native runs bracket the performance observed during this session. The CUDA/OpenGL run completed without a reported device or solver error. GPU rendering in the CPU-backed desktop averaged 3.31 ms per frame at idle and 3.19 ms in the four-worker full-load sweep. The loaded runs reached roughly 8,038 RPM and averaged 0.871×, 0.909× and 0.925× physics throughput with four, five and six workers. The software playback API reported zero underruns in those captures. The four-worker configuration remains the desktop default and achieved 62 FPS during the loaded sweep. Mean CFD steps in the two headless workloads were 16.49 µs at warm idle and 10.56 µs at full load. The 2× headroom and continuous full-load real-time objectives remain open.

## Adaptive CFL and coupled CUDA updates

The following pairs alternated the `06a1019` binaries and the optimized build on the same host and 378-cell V8 configuration. Desktop full-load captures ran for 12 wall seconds and used the same sweep and high-speed hold.

| CPU workers | Baseline simulated s | Optimized simulated s | Baseline / optimized render FPS | Baseline / optimized underrun blocks |
|---:|---:|---:|---:|---:|
| 4 | 10.748 | 12.001 | 63.3 / 59.3 | 0 / 1 |
| 6 | 11.465 | 11.631 | 61.6 / 59.5 | 0 / 0 |

With four workers the standalone CFL scan and reduction fell from 1.445 to 0.059 s in the capture even as the simulation completed more steps. The next CFL bound is now evaluated inside RK2 and its cost appears under CFD. The calling thread claimed 5,232 otherwise unclaimed pipe groups in that run. Six workers completed 20,646 groups this way. In a separate headless dispatch experiment, six-worker wall time for 2.1 s of simulated full-load sweep fell from 26.34 s with static assignment to 8.12 s with caller assistance. That experiment also included an HLLC algebra variant that was removed from the shipped backend. These figures characterize the observed scheduling sensitivity, and the twelve-second desktop runs provide the direct release comparison.

The coupled CUDA startup case ran 29,439 steps to 0.48 simulated s. Across three alternating pairs, median wall time decreased from 4.189 to 3.647 s, moving from 0.115× to 0.132× real time. Final speed and cylinder peak pressure agreed to the printed precision. The new path launches one kernel per coupled CFD step for networks whose longest pipe has at most 128 cells. The median case reported approximately 0.39 s of upload event time, 2.34 s of compute event time, 0.13 s of download event time, 1.81 s of host synchronization wait and 1.02 s of host submission time. These intervals overlap and should be read independently. The larger-pipe graph benchmark continues to use its original multikernel path.

The installed four-worker CPU build with fixed cam timing completed 59.848 simulated seconds in a 60-second full-load capture, ending at 8,033 RPM. It rendered 3,663 frames at about 62 FPS and reported zero software audio underrun blocks. Samples every three seconds recorded private memory in 191.28–191.79 MiB and working set in 134.80–135.53 MiB. Handle count moved from 405 to 407. The observations cover the desktop process during this interval. End-to-end audio latency and GPU allocation lifetime require separate instrumentation.

The installed CUDA build ran alongside OpenGL for an eight-second startup capture. It advanced 1.117 simulated seconds, rendered at roughly 64 FPS and reported 637 software audio underrun blocks. The four-worker CPU stays the desktop default. It now sustains near-real-time simulation in this full-load capture, and the 2× headroom objective remains open.

The fixed-cam full-load mesh study used four workers and exhaust-only audio for 7.6 simulated seconds. The 378-cell, 20 mm configuration took 19.63 s wall time with a 10.61 µs mean step. The 754-cell, 10 mm configuration took 53.34 s wall time with a 5.22 µs mean step. Both completed without a positivity retry or first-order fallback on this run. [Mesh validation](VALIDATION.md#loaded-v8-mesh-sensitivity).

## Active V8 cam phasing

The installed four-worker CPU build with the active cam map advanced 59.529 simulated seconds in the requested 60-second desktop capture. At capture it held 8,110 RPM and 24 crank degrees of intake retard. The viewport reported 61.4 FPS and the software playback path reported zero underrun blocks. The physics worker reported a throughput factor of 0.947 at capture. The integrated duration and the worker's throughput sample describe different intervals. The separate offline full-load recording with trace and WAV output advanced eight simulated seconds in 17.69 wall seconds.

The active-map mesh comparison used the same four-worker exhaust-only workload as the fixed-cam study. The 20 mm run took 22.06 s with a 10.52 µs mean step. The 10 mm run took 61.18 s with a 5.18 µs mean step. Both completed 7.6 simulated seconds without a retry or first-order fallback.

## Temperature-dependent gas properties

The four-worker CPU ran the same 378-cell thermal V8 during four requested 12-second full-load desktop captures. The order was scalar, AVX2, AVX2, scalar. Both builds used the same source revision, settings and pipe dispatcher. AVX2 evaluated temperature inversion, heat capacity, reconstruction, fluxes and RK updates across four cells or faces at a time.

| Gas evaluation | Simulated seconds | Viewport FPS | Software audio underrun blocks |
|---|---:|---:|---:|
| Scalar A | 4.940 | 59.8 | 1,093 |
| AVX2 A | 8.411 | 63.9 | 0 |
| AVX2 B | 9.155 | 56.6 | 0 |
| Scalar B | 5.100 | 61.6 | 215 |
| Constant properties, AVX2 | 11.683 | 64.2 | 0 |

The two thermal AVX2 captures averaged 1.75× the integrated duration of the scalar builds. The best thermal result was 0.76 simulated seconds per requested wall second, and average CFD cost was 9.1–10.3 µs per step compared with 21.7–22.6 µs in the scalar runs. The constant-property control used the same AVX2 executable and completed 0.97 simulated seconds per requested wall second. Current measurements apply to the requested 12-second window, which includes startup and the climb to full load.

The eight-second CUDA thermal startup capture advanced 0.666 simulated seconds, rendered at 61.4 FPS, and reported 660 software audio underrun blocks. The renderer and GPU solver both completed the capture without a reported device or solver error.

## Twin-inlet reference V8

The installed release alternated the preserved 378-cell single intake and the 400-cell twin intake for 12 wall seconds each. All four CPU runs used four workers, constant gas properties and the same full-load scenario.

| Layout | Simulated seconds | Viewport FPS | Software audio underrun blocks |
|---|---:|---:|---:|
| Single A | 11.655 | 57.7 | 0 |
| Twin A | 11.103 | 63.2 | 0 |
| Twin B | 11.327 | 61.7 | 0 |
| Single B | 11.773 | 64.2 | 0 |

The twin intake advanced 0.93–0.94 simulated seconds per requested wall second. The 8-second CUDA startup with twin inlets advanced 1.056 simulated seconds at 61.6 FPS, with 647 software audio underrun blocks. These runs verified concurrent OpenGL rendering and the twin-inlet topology on both backends. Full real-time physics and system-level audio latency remain open. Logs and viewport captures are in `captures/intake-layout/release`.

The four-worker headless intake-only eight-second sweeps achieved 1.022× real time for the single inlet, 0.958× for the twin reference with constant properties and 0.725× for the same twin setup with temperature-dependent properties. All three used the CLI trace and WAV export at 48 kHz.

## Twin-inlet real-time check and long-duration runs

These runs used the installed CUDA-enabled release (MSVC 19.44, AVX2, constant gas properties, four CPU workers) with the final shared playback module. The shell wall time includes process startup and the single 256-frame default audio block uses six prepared buffers (32 ms device queue). Headless 8-second CLI runs were repeated three times each without trace or WAV output to show session variance; the desktop captures are single runs.

| Run | Simulated seconds | Wall seconds | Throughput | Last reported FPS | Starved audio blocks |
|---|---:|---:|---:|---:|---:|
| Headless CLI full load, twin 400 cells, 3 runs | 8.000 | 8.85 / 8.99 / 8.85 | 0.904 / 0.890 / 0.904× | — | Offline |
| Headless CLI full load, single 378 cells, 3 runs | 8.000 | 8.32 / 8.43 / 8.22 | 0.961 / 0.949 / 0.973× | — | Offline |
| Headless CLI full load, twin with WAV only | 8.000 | 8.33 | 0.961× | — | Offline |
| Headless CLI full load, twin with WAV + CSV trace | 8.000 | 9.52 | 0.840× | — | Offline |
| Desktop full load, 30 s | 26.337 | 31.29 | 0.842× | 60.4 | 1,957 |
| Desktop full load, 60 s | 52.606 | 60.35 | 0.872× | 56.2 | 4,065 |
| Desktop full load, 120 s | 105.376 | 120.71 | 0.873× | 64.2 | 7,913 |
| Desktop warm start/idle, 30 s | 30.021 | 31.27 | 0.960× | 61.9 | 0 |

The idle run reached 854 RPM with a full ring after startup and no starved blocks. The full-load runs reached about 8,124 RPM and starved the playback ring as soon as the simulation fell below the 48 kHz device clock; the device queue itself never drained. The three twin runs executed about 766,000 steps each with a 10.44 µs mean step, zero retries and zero first-order fallbacks; the three single runs executed about 765,000 steps each with a 10.46 µs mean step. The extra 22 intake cells in twin mode account for roughly 5–6% of wall time, and repeat variance is of the same order; the earlier single-pair 0.840×/0.976× difference was amplified by trace output and session noise. Single runs with WAV only measured 8.20 s (0.976×). The desktop 60- and 120-second profiles measured 38.74/10.998/5.29 s and 77.36/22.61/10.35 s in CFD/coupling/thermodynamics, about 92% of wall time inside the engine worker. Rendering FPS remained around 60 while physics ran at 0.87–0.90×, illustrating why render rate is not a simulation-throughput measure.

Process memory was sampled every 3 s. Over the 60-second run, private bytes held 136.4–136.6 MiB, working set 73.7–74.0 MiB and handles 402–404. Over the 120-second run, working set held 74.5–77.9 MiB and handles 410–442; private bytes stayed at 137.4 MiB until about 27 s, stepped once to about 425 MiB, and returned to 390 MiB at 102 s without further growth. The earlier standalone-pipe sanity run at 1,000 cells and 96 steps measured 30.36 M CPU cell updates/s, within session-to-session variation of the stored sweep. [Audio throughput measurements](AUDIO_QUALITY.md#throughput-and-software-underruns).

## Reproduction

`scripts/benchmark.ps1 -Cuda` records the standalone pipe matrix, warm-idle and full-load headless runs, and desktop CPU/CUDA runs. The audio latency display reports queued frames divided by 48 kHz. Actual acoustic latency through the system driver and output hardware requires a loopback measurement. GPU timings use elapsed OpenGL queries. CPU render submission and frame rate are separate metrics.

## Exhaust acoustic chain cost (2026-12-17)

The new exhaust chain (per-cylinder runner source, conditioning, partitioned FFT convolution, procedural modal IR, order-tracking notches and leveler) was measured inside the held-speed CLI runs on this host with 10 threads, 48 kHz stereo exhaust-only PCM, WAV export and CSV trace:

| Operating point | Simulated s | Wall s | RTF | audio_s | audio_s per simulated s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 4,000 RPM dyno hold (pedal 0.55) | 8 | 8.05 | 0.994 | 0.531 | 0.066 |
| 2,500 RPM dyno hold (pedal 0.18) | 8 | 7.13 | 1.123 | 0.528 | 0.066 |

The earlier 0.87-0.90x twin-inlet steady throughput measurements in this document were taken before the acoustic change and include session-to-session variation; the audio chain adds only about 0.07 s of CPU per simulated second and does not change physics timesteps or parity. Run performance captures sequentially with no other audio/build workload active.
