# V8 recordings

These stereo 48 kHz PCM recordings use the twin-intake V8 in `configs/v8.json`.

| File | Scenario | Duration |
|---|---|---:|
| [v8-start.wav](v8-start.wav) | Starter engagement, firing and deceleration toward idle | 2.4 s |
| [v8-loaded-sweep.wav](v8-loaded-sweep.wav) | Full-throttle acceleration under virtual dynamometer load | 8.0 s |

`python scripts/record_scenarios.py --exe out/kinetra_cli.exe` renders all twelve scenarios with their raw engine traces and audio diagnostics.
