# Benchmarks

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

The calibrated configuration has 378 pipe cells at nominal 20 mm. Desktop runs used an eight-second wall-time capture, the startup/idle control sequence, 48 kHz stereo output and 256-frame device buffers.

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

## Reproduction

`scripts/benchmark.ps1 -Cuda` records the standalone pipe matrix, warm-idle and full-load headless runs, and desktop CPU/CUDA runs. The audio latency display reports queued frames divided by 48 kHz. Actual acoustic latency through the system driver and output hardware requires a loopback measurement. GPU timings use elapsed OpenGL queries. CPU render submission and frame rate are separate metrics.
