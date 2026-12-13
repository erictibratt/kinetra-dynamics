# Progress

## Implemented

- M0 and M1 have a native OpenGL test bench, procedural engine assembly, interactive camera, material and shadow passes, data-driven mechanical movement, independent real-time scheduling, slow motion, step and reset. The desktop has a real Windows audio device path and records generated audio to PCM WAV.
- M2 has an analytical CPU validation suite for shocks, rarefactions, acoustics, reflection, resonance, area flow, conservation and choked restrictions. The UI maps actual 1D cell values onto curved pipe meshes.
- M3 has a CUDA resident-field backend, per-step coupled port exchange, graph-batched isolated-pipe benchmarks, and CPU/GPU parity tests. Both backends are selectable in the desktop and CLI.
- M4 and M5 have torque-driven cranking, idle and load response; ignition and fuel cut; cylinder mass and energy ledgers; plenum, runner, collector, resonator and outlet coupling; and configurable dual, H and X exhaust arrangements. Engine operation and both crossover paths have conservation coverage.
- M6 has layered intake, exhaust, mechanical and turbulence audio, stereo radiation paths, asynchronous playback, recording, scenario automation, waveform/FFT/spectrogram/order analysis and a reference-comparison workflow.
- M7 and M8 have a live dyno with torque and speed-holding controls, an offline calibration report, editable validated JSON, and working V8 and inline-four configurations.

## Still open

- M6 acceptance needs metered reference recordings and perceptual testing. Instrumented live audio runs need to meet continuity targets under load.
- M7 calibration needs additional high-speed breathing and combustion data. The current model underpredicts published R8 power near rated speed.
- M9 target throughput, system-level audio latency, extended GPU sanitizer and leak runs, renderer portability and long-duration verification remain open. The benchmark report distinguishes isolated and coupled execution.

Current build and test commands are in README.md. ARCHITECTURE.md records interface and modeling decisions. VALIDATION.md, BENCHMARKS.md and AUDIO_QUALITY.md separate evidence from remaining estimates.
