# Progress

## Implemented

- M0 and M1 have a native OpenGL test bench, procedural engine assembly, interactive camera, material and shadow passes, data-driven mechanical movement, independent real-time scheduling, slow motion, step and reset. The desktop has a real Windows audio device path and records generated audio to PCM WAV.
- M2 has an analytical CPU validation suite for shocks, rarefactions, acoustics, reflection, resonance, area flow, conservation and choked restrictions. The UI maps actual 1D cell values onto curved pipe meshes.
- M3 has a CUDA resident-field backend, per-step coupled port exchange, graph-batched isolated-pipe benchmarks, and CPU/GPU parity tests. Both backends are selectable in the desktop and CLI.
- M4 and M5 have torque-driven cranking, idle and load response; ignition and fuel cut; cylinder mass and energy ledgers; plenum, runner, collector, resonator and outlet coupling; and configurable dual, H and X exhaust arrangements. Engine operation and both crossover paths have conservation coverage.
- M6 has layered intake, exhaust, mechanical and turbulence audio, stereo radiation paths, asynchronous playback, recording, scenario automation, waveform/FFT/spectrogram/order analysis and a reference-comparison workflow.
- M7 and M8 have a live dyno with torque and speed-holding controls, an offline calibration report, editable validated JSON, and working V8 and inline-four configurations.
- CPU adaptive stepping prepares the next CFL bound in the accepted RK stage, with AVX2 also handling primitive recovery and slope limiting. Dispatch workers and the caller can share unstarted groups. Four workers advanced 59.85 simulated seconds in a 60-second desktop full-load capture with zero reported software audio underruns.
- Compact CUDA networks now run both RK stages and report reduction in one kernel. The CUDA conservation suite includes transactional rejection, short-pipe field parity and port-flux tests. The CLI exports CUDA phase timings and the trapped charge data needed to diagnose high-speed power.
- The controlled 20 mm and 10 mm mesh studies found less than 0.3% high-speed hold power or fresh-charge sensitivity in the V8 with fixed and active timing, with a measurable change in the exhaust spectrum and up to a 2.8× increase in wall time. The rated-power gap remains a model calibration problem.
- The V8 uses load- and speed-dependent intake cam phasing derived from static timing sensitivity tests. The accepted phase angles drive the cam lobes, valve motion and flow areas. The active map raised loaded output from 263.2 to 285.1 kW in the 7,750 RPM bin. The 50 RPM bin centered at Audi's rated 7,800 RPM yielded 286.0 kW, 7.4% below the published figure. All 12 stereo recordings were regenerated with zero clipped frames.
- The engine can run with temperature- and composition-dependent gas properties across the cylinders and all coupled ducts and tanks, on scalar CPU, AVX2 and CUDA. The closure has heat-capacity reference data, adiabatic work, hot acoustics and conservative coupling checks. The thermal V8 completed all 12 recordings with no clipping, first-order fallbacks or retries. It produced 208.5 kW near rated speed. The calibrated V8 defaults to constant properties while thermal-mode full-load breathing and heat release are being calibrated.

## Still open

- M6 acceptance needs metered reference recordings, perceptual testing and device loopback latency. Four CPU workers sustained software playback in the measured full-load capture. The small-network CUDA path remains too slow for uninterrupted playback.
- M7 calibration needs additional high-speed breathing and combustion data. The current model underpredicts published R8 power near rated speed.
- M9 target throughput, system-level audio latency, extended GPU sanitizer and leak runs, renderer portability and long-duration verification remain open. The benchmark report distinguishes isolated and coupled execution. NVIDIA Compute Sanitizer requires a functioning WDDM debugger interface on this host before it can verify the coupled backend.

Current build and test commands are in README.md. ARCHITECTURE.md records interface and modeling decisions. VALIDATION.md, BENCHMARKS.md and AUDIO_QUALITY.md separate evidence from remaining estimates.
