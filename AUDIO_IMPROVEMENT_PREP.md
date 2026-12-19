# Engine/exhaust audio improvement preparation (Phase A, 2026-12-19)

This pass prepares the first opt-in engine/exhaust improvement candidate round on top of the approved current standard (`audioDefaultOptions()` = conservative legacy-anchored chain). DeepSeek implemented and measured the candidates; the later sparse Astra medium review and user listening have not happened yet. No engine/ECU/vehicle/track physics, default audio path, `--audio-legacy`, `--audio-candidate-full`, or excluded vehicle/cabin/binaural/third-party features were changed. The zero-load V8 trace, default 12-scenario PCM hashes and both historical baselines are unchanged.

## Candidate flags and designs

All controls are neutral/default-off in `AudioOptions{}` and `audioDefaultOptions()`; each named preset starts from `audioDefaultOptions()` and individual flags after a preset still override fields. Both `kinetra_cli` and `kinetra_drive.exe` accept the new flags; `audio_diag` adds `attack_gain`, `agc_limiter_stabilize`, `attack_events`, `attack_rms`, `agc_eff_weight` and the desktop log adds `audio_attack_gain`/`audio_agc_limiter_stabilize`. Functions live in `include/kinetra/audio.hpp` / `src/audio.cpp`.

| Candidate flag | Exact option composition | Design and why |
|---|---|---|
| `--audio-candidate-resonance` | default + `--modal-430-gain-db -4.5 --modal-430-q-scale 0.75` (`proceduralMode430GainDb=-4.5`, `proceduralMode430QScale=0.75`) | Targets the verified dominant 433.6 Hz / +43.19 dB procedural IR mode (430 Hz mode amplitude 1.0, decay 0.015 s, Q 20.26) that locks orders crossing ~430 Hz. Only the procedural IR mode is changed; AGC, runner source, noise, gate and path propagation stay legacy-anchored. |
| `--audio-candidate-attack` | default + `--attack-gain 10` (alias `--exhaust-attack-gain`; `exhaustAttackGain=10.0`, valid `[0,64]`, `0` disables and is bit-identical to default) | Adds reduced-order combustion/valve firing-event exhaust attack detail in 1–4 kHz without a new fixed master gain: per-cylinder burn-start rising edges from read-only `cylinderBurning` flags (even-fire crank-angle fallback when flags are invalid) trigger deterministic per-bank 1–4 kHz noise bursts (0.70 ms envelope, 1450 Hz Q 0.9 band-pass + 2.6 kHz 4th-order low-pass), routed through the existing duct/spatial bank paths. Event amplitude scales with load (`0.65 + 0.35*load`), is normalized by per-bank firing rate, and is scheduled by the smoothed ear 1–4 kHz exhaust detector so relative presence stays energy-consistent across engines/RPM. It is summed before the legacy AGC, notches and state gate; loudness/RMS and 16-bit headroom are preserved. |
| `--audio-candidate-dynamics` | default + `--agc-correction 0.5 --agc-limiter-stabilize` (`agcCorrectionWeight=0.5`, `agcLimiterStabilize=true`) | Restores physical load/RPM level dynamics by applying half the legacy AGC dB correction around the calibrated base gain (`0.013`). New limiter stabilization blends effective AGC weight toward legacy `1.0` using a 0.25 s smoothed read-only `EngineState::limiter` activity, keeping limiter cycling bounded; inactive limiter leaves weight exactly `0.5` bit-identically. Soft limiter and peak limits unchanged. |

## Baseline reproduction and known issues

`scripts/audio_phase_a.py` renders 14 identical scenarios (the 12 regression scenarios plus `inline6-hold4000` and `v8-single-hold4000`) for default and each candidate as stereo 48 kHz 32-bit float WAVs, uses `--audio-diagnostics`, checks the 12 classical scenarios against `tests/audio_baseline_candidate_v1.json` (default PCM16 `float32 -> pcm16` hashes: **12/12 bit-identical**), and exports float-domain RMS-matched stereo 16-bit TPDF A/B pairs plus common-gain un-matched 16-bit pairs and a report. No issues were reported (0 clipping, 0 non-finite samples, peaks below -0.02 dBFS).

Representative current-default measurements (whole clip unless noted):

| Scenario | RMS / peak dBFS | Crest dB | 250–1000 Hz dBFS | 1–4 kHz dBFS | 4–10 kHz dBFS | 420–445 Hz narrow dBFS | Notes |
|---|---:|---:|---:|---:|---:|---:|---|
| v8-warm-idle | -15.17 / -8.89 | 6.28 | -28.0 | -42.8 | -50.1 | -32.0 | 1–4 kHz is 27.6 dB below RMS |
| v8-hold4000 | -17.01 / -8.38 | 8.64 | -18.3 | -39.5 | -50.6 | -24.7 | 430 Hz mode controls body |
| v8-limiter | -17.56 / -7.64 | 9.92 | -19.4 | -32.2 | -48.8 | -31.8 | 10 ms RMS P95–P5 settled **2.544 dB** |
| v8-full-load | -17.04 / -8.27 | 8.77 | -18.7 | -34.5 | -50.3 | -29.9 | |
| v8-rapid-rev | -17.20 / -8.04 | 9.17 | -19.1 | -34.9 | -48.9 | -26.9 | |
| v8-start | -16.14 / -8.89 | 7.25 | -24.7 | -40.0 | -49.6 | -32.6 | base mix first >-60 dBFS at 0.11 s; exhaust gate holds catch |
| v8-shutdown | -19.92 / -8.89 | 11.02 | -28.3 | -43.5 | -53.0 | -32.5 | last 10 ms block >-60 dBFS at 2.32 s (450 RPM gate stop; `--shutdown-tail` remains opt-in and separate) |

- **430 Hz resonance:** `audio_fidelity_diagnostics.py` sweep measured the default post-IR/pre-IR transfer peak at **433.59 Hz, +43.19 dB**, versus mean **+29.66 dB** (280–360 Hz) and **+25.89 dB** (560–760 Hz) neighbors (peak-to-neighbor dominance 15.42 dB). The 420–440 Hz energy share in the sweep rose to mean 15.6% / max 75.5% (3000–4000 RPM) and 22.8% / 82.2% (4000–5000 RPM), and 11.6% / 47.4% (6000–7000 RPM).
- **Dynamics/limiter:** default full-load minus warm-idle last-second RMS is **-2.84 dB** and rapid-rev gas-on minus post-lift/tail is **-0.51 / -0.26 dB** (legacy AGC flattens physical dynamics). The limiter flag cycles at ~8.4 Hz in phase-2 measurements; default 10 ms RMS P95–P5 is 2.544 dB.
- **Weak 1–4 kHz detail:** default 1–4 kHz energy is 12–28 dB below RMS across scenarios and the 2 kHz octave is especially weak relative to the 1 kHz octave; existing base layers are 27–47 dB below exhaust so generic gain is not the fix.

## Objective candidate results

Full per-scenario metrics are in ignored `captures/audio-astra-prep/phase-a-summary.md` / `phase-a-report.json`. Matched deltas normalize by whole-clip mono RMS; steady-window columns use the last-second/gas-on/pre-cut window. All 42 candidate scenarios have 0 clipped samples and finite output; peaks are -7.26 dBFS or lower.

| Candidate | Whole 1–4 kHz matched Δ | Whole 4–10 kHz matched Δ | 420–445 Hz matched Δ | 430 sweep transfer | Crest Δ | Max key-order matched Δ | Derived dynamics / limiter |
|---|---:|---:|---:|---:|---:|---:|---|
| resonance | +0.15..+4.81 dB (mean +1.15) | +0.15..+4.55 dB | **-6.92..-3.14 dB** | 433.59 Hz **+37.42 dB**; peak-to-neighbor **7.39 dB**; 420–440 mean share (3–4k/4–5k RPM) 6.0%/11.7%, max 37.0%/47.5% | -0.22..+0.81 dB | mostly ≤1.8 dB; up to 3–5 dB on some topology/order cases | dynamics balance unchanged (-2.84 dB); limiter P95 2.964 dB |
| attack | **+0.21..+2.64 dB** (mean +1.33; idle +1.01, 2500 +1.41, 4000 +2.42, 7800 +1.29, full-load +1.76, boxer6 +1.10, inline4 +2.26, inline6 +1.09, v8-single +2.64, limiter +0.21) | **-0.07..+0.05 dB** | -0.67..+0.09 dB | IR unchanged | -0.19..+0.30 dB | ≤1.39 dB (most <0.3 dB) | dynamics balance unchanged (-2.86 dB); limiter P95 2.599 dB |
| dynamics | whole-clip values reflect changed gain envelope (-6.51..+1.10 dB); **steady 1–4 kHz -2.43..+0.17 dB** (hold4000 -2.43, v8-single -2.40, others ≥-0.75) | whole -4.02..+0.10; steady -0.74..+0.09 dB | whole -5.45..+2.09 dB | IR unchanged | +1.06..+4.23 dB | large envelope-dependent shifts; steady repeats unchanged | **full-load vs idle -2.84 → +9.28 dB**; gas-on/post-lift -0.51 → +2.58 dB; gas-on/tail -0.26 → +5.38 dB; **limiter P95 3.082 dB** (plain weight 0.5 was 5.20 dB) with effective AGC weight 0.924 at limiter |

Interpretation and honest tradeoffs:

- **Resonance** clearly removes the dominant 430 Hz peak (narrow band 3.1–6.9 dB lower; sweep dominance roughly halved) while keeping the legacy AGC/source/noise character and zero clipping. Because AGC compensates overall level, other octaves rise +1–4 dB relative to the attenuated 430/500 Hz band (whole max octave 1.3–5.1 dB); inline-4 and boxer6 show the largest matched shifts (steady max octave ~6.0/5.9 dB). It is a real timbre/body change that must be listened to, not a free spectral fix.
- **Attack** adds presence consistently across engines with overall RMS/crest almost unchanged and 4–10 kHz essentially untouched. Most of its energy fills the weak 2 kHz octave: steady-window 2 kHz-octave matched increase is +3.2–9.8 dB (idle ~+3.4 dB, hold4000 +7.1 dB, hold7800 +9.8 dB, full-load +7.6 dB), while the whole 1–4 kHz band rises +0.2–2.6 dB. That is a large relative change in a previously small band; risk is a bright/noisy/hissy character, especially at high load/RPM, and needs listening. `--attack-gain` is a linear knob (candidate 10; lower values scale the added power quadratically), so a gentler setting can be auditioned without code changes. No fixed-gain/quantization issue: legacy AGC remains in front and peaks/crest are safe.
- **Dynamics** restores the previously proposed physical level spread cleanly with safe peaks/no clipping, and the new limiter stabilization keeps limiter modulation near the default (3.082 vs 2.544 dB; plain weight 0.5 gave 5.20 dB) rather than raising it. Tradeoff: idle/shutdown are ~12 dB quieter un-matched (matched pairs required for timbre listening) and the weighted AGC still changes steady harmonic compression slightly (hold4000/v8-single steady 1–4 kHz -2.4 dB; other steady scenarios ≥-0.75 dB). It is the most conservative timbre candidate but the largest loudness-dynamics change.

## Listening files and diagnostics (ignored captures)

All paths below are under `captures/audio-astra-prep/` (not committed):

- **Current default float renders:** `float/default/<scenario>.wav` (14 scenarios, stereo 48 kHz 32-bit float).
- **Candidate float renders:** `float/resonance|attack|dynamics/<scenario>.wav`.
- **Stereo level-matched A/B pairs (listen first):** `listening/<candidate>/<scenario>-A-default.wav` and `-B-<candidate>.wav` for 3 candidates × 14 scenarios = 42 pairs / 84 WAVs. Integrity: all stereo 48 kHz 16-bit, max pair RMS mismatch 0.0000 dB, max peak -1.000 dBFS, 0 clipped samples.
- **Common-gain un-matched pairs (for dynamics listening):** `unmatched16/<candidate>/<scenario>-A-default.wav` and `-B-<candidate>.wav` (84 WAVs, one global +6.27 dB gain across the whole matrix, max peak -1.000 dBFS, 0 clipped). Use these for the dynamics candidate because per-clip RMS matching intentionally removes its level differences.
- **Tagged traces:** `traces/<scenario>.csv`; **reports:** `phase-a-report.json`, `phase-a-summary.csv`, `phase-a-summary.md`, `metadata.json`, `pair-integrity.json`, `sample-rate-check/sample-rate-check.json`.
- **Resonance sweep diagnostics:** `sweep-default/sweep/{final.wav,stems,sweep*.csv,sweep*.json,sweep-analysis.svg}` and `sweep-resonance/...` (default and `--audio-candidate-resonance`, 32 s `sweep-8000`). Sweep transfer peak/neighbor and 420–440 Hz share numbers above come from these two reports.
- **Regression verification logs:** `default-regression.log` and `build-test.log`.

Reproduce from the repo root (writes only ignored captures):

```powershell
python scripts/audio_phase_a.py --exe build/release/kinetra_cli.exe --output captures/audio-astra-prep --jobs 4 --threads 4
python scripts/audio_fidelity_diagnostics.py --exe build/release/kinetra_cli.exe --output captures/audio-astra-prep/sweep-default --mode sweep --threads 4 --audio-args=--audio-candidate
python scripts/audio_fidelity_diagnostics.py --exe build/release/kinetra_cli.exe --output captures/audio-astra-prep/sweep-resonance --mode sweep --threads 4 --audio-args=--audio-candidate-resonance
```

## Verification, tests and residual risks

- **CPU build/tests (required command):** `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release` — **4/4 passed** (`validation` 217.83 s, `vehicle_physics` 1.44 s, `visual_model` 7.54 s, `engine_operations` 7.29 s; total 234.12 s). No CUDA build/tests were run in this pass (no engine/CUDA code changed).
- **New validation coverage (`tests/validation.cpp`, `audioPhaseACandidates`):** option range/NaN rejection, neutral default fields, preset composition, default bit-identity against `audioCandidateOptions()`, zero attack-gain bit-identity, resonance distinction/determinism/bounds, attack firing-event activity, deterministic repeats, monotonic gain scaling, high-frequency ratio increase, silence without events, all five engine topologies, limiter-stabilization inertness without limiter, convergence toward legacy AGC and determinism under sustained limiter, and overload bounding for all candidates.
- **Default regression:** `scripts/audio_regression.py ... --audio-args=--audio-candidate --baseline tests/audio_baseline_candidate_v1.json --no-repeat` reports **12/12 bit-identical**, 0 clipped, max octave/order delta 0.00 dB; `scripts/audio_phase_a.py` independently reports 12/12 default PCM16 hashes bit-identical and `issues=[]`.
- **Zero-load V8 trace:** `build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/audio-phaseA-zero-load.csv` — `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` (exact).
- **48/96 kHz check:** 2 s warm-idle renders at 48 and 96 kHz (`sample-rate-check.json`) have 0 clipping for default and all candidates, but retain the legacy chain's known rate dependence (default 96–48 matched octave deltas 125 Hz +3.5 dB, 500 Hz -0.28, 1 kHz -2.92, 4 kHz -5.08, 8 kHz -9.59 dB; RMS -15.17 → -14.35 dBFS). Attack's physical-time 1–4 kHz filter gives similar 96–48 shifts (1 kHz -2.79, 2 kHz -2.10, 4 kHz -4.20, 8 kHz -9.56 dB) rather than improved parity; resonance is similar and dynamics shows slightly larger rate RMs spread. `--rate-hardening` remains the explicit opt-in hardening path and was not coupled to these presets.
- **Limitations:** no human listening or blind panel yet; attack's 2 kHz-octave emphasis and reduced-order noise-burst model need listening/cross-check against a more physical pressure-derived source before any default adoption; resonance's body/octave tradeoff and inline-4/boxer6 shifts need listening; dynamics changes idle loudness and slightly alters steady harmonic compression. All candidates stay independent/combinable opt-in experiments (`--audio-legacy` and `--audio-candidate-full` remain reproducible); `--shutdown-tail` was not folded into the dynamics candidate; absolute SPL/reference calibration (P3-1) remains open.

## Focused questions for the later Astra medium review

1. Should the attack detail be advanced as-is (event-burst 1–4 kHz layer, filling the 2 kHz dip at +3–10 dB in that octave with only +0.2–2.6 dB whole-band change), retuned to a lower `--attack-gain` (e.g., 6–7), or replaced with a pressure-derived high-frequency path? Is its overall placement before legacy AGC/state gate acceptable?
2. Is the resonance balance tradeoff (`-4.5 dB` mode gain / `0.75` Q, 430 Hz sweep dominance 15.4 → 7.4 dB, narrow band -3.1..-6.9 dB, other octaves +1–4 dB via AGC) the right amount, or should Phase A advance a gentler setting first?
3. For dynamics, should the round keep `weight 0.5 + limiter stabilization` (full-load/idle +9.28 dB, limiter P95 3.08 dB, steady hold4000 1–4 kHz -2.4 dB) or prefer a more conservative weight (0.75) or leave AGC unchanged until listening?
4. Which combination, if any, should become the first combined listening candidate after the user/Astra review (e.g., resonance + attack at conservative gain, with or without dynamics), and what measured reference/listening check is required before considering a default change?
