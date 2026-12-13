# Engine platform milestones

| Stage | Acceptance gates |
|---|---|
| M0 Foundation | Native interactive viewport, PBR lighting, audio device path, CPU/GPU timings, reproducible build and tests |
| M1 Mechanics | Configurable four-stroke geometry, physical state poses, component views, pause and slow motion, verified kinematics |
| M2 CPU CFD | Analytical shock and acoustic comparisons, conservation, grid/time convergence, pipe fields and recorded probes |
| M3 CUDA | CPU parity, sample-size sweeps, GPU timers, supported runtime selection, simultaneous rendering and checked device errors |
| M4 Combustion | Individual cylinder pressure and energy, torque-driven speed, starter, idle, throttle, load and stalled/restart behavior |
| M5 Gas network | Bidirectional runner and collector coupling, conservative junctions, outlet radiation source and verified effects of geometry changes |
| M6 Acoustics | Layered physical signal, buffering, WAV, diagnostics, repeatable scenarios, level-matched reference recordings and perceptual assessment |
| M7 Dynamometer | Full and partial load curves, pressure and temperature validation, quantified calibration uncertainty and repeatable benchmarks |
| M8 Configuration | Validated JSON with save/load, updated physical geometry, multiple configurations and backend selection |
| M9 Review | Numerical, memory, stability, rendering, audio and target hardware performance review, plus drivetrain extension points |

Vehicle dynamics and drivetrain implementation are outside this scope.
