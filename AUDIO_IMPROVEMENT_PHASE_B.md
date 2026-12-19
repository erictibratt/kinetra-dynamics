# Engine/exhaust audio improvement preparation (Phase B gentle listening set, 2026-12-19)

This pass implements the gentler Phase B listening set on top of the unchanged approved current standard (`audioDefaultOptions()`), following the Phase A preparation and the Astra medium review recommendation to keep the default unchanged and introduce gentler candidates before any combination. No engine/ECU/vehicle/track physics, default audio path, `--audio-legacy`, `--audio-candidate-full`, or Phase A presets were changed. No Astra/OpenAI call was made in this pass; the default PCM16 hashes, zero-load V8 trace and both historical baselines are unchanged.

## Phase B flags and exact compositions

All controls remain neutral/default-off in `AudioOptions{}` and `audioDefaultOptions()`; each named preset starts from `audioDefaultOptions()`. Phase A presets and their constants/flags are preserved exactly. Both `kinetra_cli` and `kinetra_drive.exe` accept the new flags in the same two-pass preset/override order as the Phase A flags, so individual flags after a preset still override fields. `audio_diag` and desktop logs continue to report the effective `modal430_db`, `modal430_q`, `attack_gain`, `agc_weight`, `agc_limiter_stabilize`, `attack_events`, `attack_rms` and `agc_eff_weight` (`audio_modal430_db`, `audio_modal430_q`, `audio_attack_gain`, `audio_agc_weight`, `audio_agc_limiter_stabilize` in the desktop log), so the new presets are visible without adding redundant fields.

| Phase B flag | Preset function | Exact option composition | Notes |
|---|---|---|---|
| `--audio-candidate-resonance-gentle` | `audioCandidateResonanceGentleOptions()` | default + `--modal-430-gain-db -3.0 --modal-430-q-scale 0.85` (`proceduralMode430GainDb=-3.0`, `proceduralMode430QScale=0.85`) | First gentle resonance setting; Phase A `--audio-candidate-resonance` stays `-4.5 dB / Q 0.75` as upper bound. |
| `--audio-candidate-attack-gentle` | `audioCandidateAttackGentleOptions()` | default + `--attack-gain 7.0` (`exhaustAttackGain=7.0`) | First gentle attack setting; Phase A `--audio-candidate-attack` stays gain `10.0` as stronger reference. Same reduced-order deterministic firing-event layer, linear gain. |
| `--audio-candidate-dynamics-gentle` | `audioCandidateDynamicsGentleOptions()` | default + `--agc-correction 0.75 --agc-limiter-stabilize` (`agcCorrectionWeight=0.75`, `agcLimiterStabilize=true`) | First gentle dynamics setting; Phase A `--audio-candidate-dynamics` stays weight `0.5` + stabilization. |
| `--audio-candidate-spectral` | `audioCandidateSpectralOptions()` | default + resonance-gentle (`-3.0 dB / Q 0.85`) + attack-gentle (`gain 7.0`), legacy dynamics (`agcCorrectionWeight=1.0`, `agcLimiterStabilize=false`) | First combined listening candidate: spectral balance only; add dynamics-gentle only after spectral balance is selected. |

Validation/rejection uses the existing bounds: `proceduralMode430GainDb` `[-24, 12]`, `proceduralMode430QScale` `(0.1, 4]`, `agcCorrectionWeight` `[0, 1]`, `exhaustAttackGain` `[0, 64]`, finite-only. All Phase B presets are accepted; out-of-range/NaN overrides are rejected by the same checks as before.

## Objective measurements (Phase B vs default and Phase A)

`scripts/audio_phase_b.py` renders the same 14 scenarios as Phase A (12 classical matrix scenarios plus `inline6-hold4000` and `v8-single-hold4000`) for default + the four Phase B candidates as stereo 48 kHz 32-bit float WAVs, verifies the 12 classical default scenarios against `tests/audio_baseline_candidate_v1.json` (**12/12 PCM16 hashes bit-identical**), and exports float-domain RMS-matched stereo 16-bit TPDF listening pairs plus common-gain un-matched pairs. All 70 float renders are finite with 0 clipped samples; matched deltas below normalize by whole-clip mono RMS unless marked steady (last-second/gas-on/pre-cut window). True peak is a documented 4x local windowed-sinc estimate around significant maxima, not a full oversampled meter.

### Whole-matrix matched ranges (14 scenarios)

| Candidate | Whole 1–4 kHz Δ dB | Whole 4–10 kHz Δ dB | 420–445 Hz narrow Δ dB | 2 kHz octave Δ dB | Crest Δ dB | Max octave Δ dB | Max key-order Δ dB | Steady 1–4 kHz Δ dB | Steady 2 kHz octave Δ dB | Max true peak dBFS | Limiter 10 ms P95–P5 dB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| default | reference | reference | reference | reference | reference | reference | reference | reference | reference | -7.57 | 2.544 |
| Phase A resonance (`-4.5 dB / Q 0.75`) | +0.15..+4.81 (mean +1.15) | +0.15..+4.55 | -6.92..-3.14 | -0.55..+3.66 | -0.22..+0.81 | 1.26..5.11 | 0.85..5.46 | +0.01..+6.06 | -0.50..+5.27 | — | 2.964 |
| **Phase B resonance-gentle** (`-3.0 dB / Q 0.85`) | +0.13..+3.18 (mean +0.84) | +0.13..+3.02 (mean +0.89) | **-4.14..-1.69** (mean -2.93) | -0.25..+2.35 (mean +0.41) | -0.25..+0.63 | 0.90..3.08 | **0.62..3.17** | +0.03..+4.08 (mean +1.07) | -0.36..+3.52 | -8.76..-7.57 | 2.807 |
| Phase A attack (`gain 10`) | +0.21..+2.64 (mean +1.33) | -0.07..+0.05 | -0.67..+0.09 | +1.35..+6.96 | -0.19..+0.30 | 1.35..6.96 | 0.04..1.39 | +0.12..+4.54 | +1.34..+9.83 | — | 2.599 |
| **Phase B attack-gentle** (`gain 7`) | **+0.08..+1.55** (mean +0.74) | -0.04..+0.05 | -0.49..+0.06 | +0.65..+4.82 (mean +2.73) | -0.14..+0.19 | 0.65..4.82 | 0.02..0.73 | +0.06..+2.85 | +0.75..+7.20 | -8.93..-7.63 | 2.567 |
| Phase A dynamics (`weight 0.5` + stab.) | -6.51..+1.10 | -4.02..+0.10 | -5.45..+2.09 | -6.24..-0.07 | +1.06..+4.23 | 0.47..7.83 | 0.80..3.40 | -2.43..+0.17 | -2.67..-0.14 | — | 3.082 |
| **Phase B dynamics-gentle** (`weight 0.75` + stab.) | -3.52..+0.78 (mean -0.44) | -2.36..+0.04 | -3.18..+1.04 | -3.31..-0.03 | +0.28..+2.08 | 0.23..3.88 | 0.52..1.84 | -1.20..+0.11 (mean -0.31) | -1.34..-0.07 | -14.81..-7.81 | **2.711** |
| **Phase B spectral** (res.-gentle + atk.-gentle, legacy dynamics) | +0.63..+3.81 (mean +1.38) | +0.10..+3.03 (mean +0.89) | -4.53..-1.79 (mean -2.97) | +0.90..+4.92 (mean +2.75) | -0.16..+0.69 | 1.46..4.92 | 0.72..3.17 | +0.38..+4.70 (mean +1.86) | +0.91..+7.29 | -8.76..-7.58 | 2.852 |

Representative deltas for the four gentle candidates (full per-scenario table in ignored `captures/audio-phase-b/phase-b-summary.md` / `.csv` and `phase-b-report.json`):

- **resonance-gentle** attenuates the narrow 420–445 Hz band by 1.69–4.14 dB (about half of Phase A resonance's -3.14..-6.92 dB) with whole 1–4 kHz +0.13..+3.18 dB and max octave 0.90–3.08 dB (Phase A 1.26–5.11 dB). Inline-4 remains the largest matched shift (whole 1–4 kHz +3.18, steady +4.08, max octave ~3.08 dB); most V8 holds are smaller (steady 1–4 kHz +0.03..+2.31 dB; hold4000 +2.28, v8-single +2.31) as AGC partially compensates the removed modal energy.
- **attack-gentle** adds 1–4 kHz presence with whole 1–4 kHz +0.08..+1.55 dB (mean +0.74, vs Phase A mean +1.33) and 4–10 kHz essentially unchanged (-0.04..+0.05 dB). Its 2 kHz-octave emphasis is still the dominant timbre change: whole +0.65..+4.82 dB, steady-window +0.75..+7.20 dB (v8-limiter +0.75, warm idle +2.05, hold4000 +4.82, hold7800 +7.20, full-load +5.27, inline4 +3.49, boxer6 +3.73).
- **dynamics-gentle** restores part of the physical level spread: full-load minus warm-idle last-second RMS is **+3.22 dB** (default -2.84, Phase A +9.28); rapid-rev gas-on minus post-lift **+1.01 dB** (default -0.51, Phase A +2.58); gas-on minus tail **+2.57 dB** (default -0.26, Phase A +5.38); limiter versus warm-idle **+3.56 dB** (default -2.67, Phase A +9.79). Unmatched RMS shifts are large at idle/low-RPM (-6.43..-0.41 dB; true peak -14.81..-7.81 dBFS), so matched pairs are required for timbre listening and common-gain pairs for dynamics. Steady 1–4 kHz matched change is only -1.20..+0.11 dB, crest +0.28..+2.08 dB, limiter P95–P5 2.711 dB vs default 2.544 and Phase A 3.082.
- **spectral** combines resonance-gentle's 430 attenuation with attack-gentle's 2 kHz lift; whole 430 narrow -4.53..-1.79 dB and steady 2 kHz octave +0.91..+7.29 dB, true peak -8.76..-7.58 dBFS, limiter P95 2.852 dB. Combo overlap is quantified below.

### Limiter envelope modulation and gain recovery (v8-limiter)

10 ms RMS envelope modulation is measured over 1.5–5.0 s after mean removal with a Hann-windowed FFT; amplitudes are dB modulation of the envelope at the ~8.4 Hz limiter-flag frequency and harmonics. Gain recovery uses post-mastering stems from default, dynamics-gentle, Phase A dynamics and a weight-0 reference (`--audio-candidate --agc-correction 0`, applied gain = base 0.013) to recover applied-gain ratio and effective AGC weight `w = log(candidate/ref) / log(default/ref)` over 10 ms blocks (blocks where the default AGC gain is within ~5% of base are ill-conditioned for `w` and excluded from the weight statistics: 436/500 usable blocks); entry time is measured from limiter engagement at 1.721 s to 63%/90% of the post-engagement weight shift. The measured pre-engagement weights match the configured 0.75/0.5, and post-engagement values rise toward legacy 1.0 as designed (gentle 0.955, Phase A 0.910).

| Variant | Envelope peak Hz | 8.4 / 16.8 / 25.2 Hz modulation dB | Envelope std dB | Gain ratio min/max dB | Effective weight pre → post | Entry 63% / 90% s | Off-interval weight swing |
|---|---:|---:|---:|---:|---|---:|---:|
| default | 16.99 | -0.32 / +1.38 / +1.50 | 0.82 | — | 1.000 | reference | — |
| **dynamics-gentle** | 16.99 | -2.15 / +2.28 / +2.01 | 0.87 | -7.71 / +0.54 | 0.749 → 0.955 | 0.129 / 0.529 | +0.0127 |
| Phase A dynamics | 16.99 | -2.85 / +3.28 / +2.60 | 0.97 | -15.39 / +1.09 | 0.498 → 0.910 | 0.249 / 0.529 | +0.0260 |

- Envelope modulation near the limiter cycle/harmonics stays close to default for dynamics-gentle (std 0.87 vs 0.82 dB; 16.8 Hz +2.28 vs +1.38 dB; Phase A +3.28 dB), and limiter 10 ms RMS P95–P5 is 2.711 dB (between default 2.544 and Phase A 3.082).
- Resonance-gentle (and spectral) change the limiter envelope spectrum: peak envelope modulation moves from 16.99 Hz to 8.50 Hz with 8.4 Hz amplitude ~3.94/4.09 dB vs default -0.32 dB and P95 2.807/2.852 dB (Phase A resonance was 2.964 dB). This is a real timbre/mode interaction with the legacy AGC/limiter loop and should be listened to, not a free change.
- The v8-limiter scenario ends with the limiter still cycling; off-interval weight swings measure the observable partial exit recovery between cycles rather than a full settled exit.

### Resonance sweep diagnostics (32 s `sweep-8000`, default vs resonance-gentle)

Generated with `scripts/audio_fidelity_diagnostics.py --mode sweep` under `captures/audio-phase-b/sweep-default` and `sweep-resonance-gentle`:

| Variant | Transfer peak (Hz / dB) | 280–360 Hz mean dB | 560–760 Hz mean dB | Peak-to-neighbor mean dominance dB | 3–4k RPM 420–440 mean/max | 4–5k RPM mean/max | 6–7k RPM mean/max |
|---|---:|---:|---:|---:|---:|---:|---:|
| default | 433.59 / +43.19 | +29.66 | +25.89 | +15.42 | 15.6% / 75.5% | 22.8% / 82.2% | 11.6% / 47.4% |
| **resonance-gentle** | 433.59 / **+39.66** | +31.78 | +27.02 | **+10.26** | **9.1% / 52.5%** | **16.0% / 62.7%** | **5.8% / 23.8%** |
| Phase A resonance (reference) | 433.59 / +37.42 | — | — | +7.39 | 6.0% / 37.0% | 11.7% / 47.5% | — |

Resonance-gentle lowers the transfer peak by 3.53 dB, reduces peak-to-neighbor dominance from 15.42 to 10.26 dB (Phase A upper bound 7.39 dB) and cuts the 420–440 Hz share in the 3–5k RPM sweep ranges by about 6–7 percentage points mean and 20–24 points max, leaving more of the 430 Hz coloration than Phase A. Sweep harmonic-crossing/coloration must be checked by listening (slow loaded sweeps 3–5k RPM and steady holds).

### Combo-spectral overlap vs single gentle candidates

Matched dB differences between spectral and each single gentle candidate, and additivity residual of spectral vs `(resonance-gentle + attack-gentle - default)`:

| Metric | spectral vs resonance-gentle (mean, range) | spectral vs attack-gentle (mean, range) | Additivity residual (mean, range) |
|---|---:|---:|---:|
| Whole 1–4 kHz | +0.55 (+0.05..+1.14) | +0.65 (+0.06..+2.49) | -0.19 (-0.70..-0.03) |
| Whole 4–10 kHz | -0.00 (-0.05..+0.03) | +0.89 (+0.10..+3.03) | +0.00 (-0.04..+0.04) |
| 420–445 Hz narrow | -0.05 (-0.39..+0.09) | **-2.92** (-4.04..-1.68) | +0.01 (-0.04..+0.09) |
| 2 kHz octave | +2.34 (+0.57..+4.57) | +0.02 (-0.44..+0.95) | -0.39 (-1.40..-0.05) |

The two gentle controls are largely orthogonal (resonance controls 420–445 Hz, attack controls 2 kHz/1–4 kHz; spectral vs either single shows the expected other control's effect). The combo is nearly additive in whole bands (residual mean 0.00–0.19 dB) with a small negative 2 kHz residual (mean -0.39 dB, up to -1.40 dB) from the interaction of the two changes through legacy AGC/leveling. No large redundancy/overlap was found.

### 48/96 kHz warm-idle check (6 s)

| Variant | RMS 48 → 96 kHz dBFS | Peak 48/96 dBFS | 96–48 matched octave Δ dB (125/500/1k/2k/4k/8k Hz) | Clipped 48/96 |
|---|---:|---|---|---:|
| default | -15.17 → -14.35 | -8.89 / -8.98 | +2.95/+1.14/-1.70/-2.20/-1.56/-8.36 | 0/0 |
| resonance-gentle | -15.08 → -14.25 | -8.73 / -8.88 | +2.85/+1.72/-1.32/-2.74/-2.59/-8.27 | 0/0 |
| attack-gentle | -15.18 → -14.36 | -8.92 / -9.04 | +3.02/+1.01/-2.12/-0.81/-0.47/-8.22 | 0/0 |
| dynamics-gentle | -21.44 → -19.37 | -14.63 / -13.29 | +2.56/+0.90/-2.40/-3.81/-3.19/-8.72 | 0/0 |
| spectral | -15.09 → -14.26 | -8.73 / -8.91 | +2.88/+1.49/-1.76/-1.34/-1.89/-8.23 | 0/0 |

All 48/96 kHz renders are finite with 0 clipping; none of the gentle presets solve the legacy chain's sample-rate dependence (default 96–48 matched octave shifts remain multi-dB; dynamics-gentle shows a larger RMS spread and slightly larger 2–4 kHz shifts). `--rate-hardening` remains the explicit opt-in hardening path and was not coupled to these presets.

## Integrity, baseline, tests and zero-load trace

- **Default regression:** 12/12 classical default PCM16 hashes match `tests/audio_baseline_candidate_v1.json` in `scripts/audio_phase_b.py` (`default` scenario PCM16 hashes; 0 clipped, 0 non-finite across all 70 float renders), and `scripts/audio_regression.py --audio-args=--audio-candidate --baseline tests/audio_baseline_candidate_v1.json --no-repeat` reports **12/12 bit-identical**, 0 clipped, max octave/order delta 0.00 dB (`captures/audio-phase-b/default-regression.log`).
- **Listening-pair integrity:** 56 matched stereo A/B pairs = 112 16-bit TPDF WAVs (`max_pair_rms_mismatch_db = 0.000003 dB`, max peak -1.000 dBFS, 0 clipped, all stereo/48 kHz/16-bit); 56 common-gain un-matched pairs = 112 16-bit WAVs with one global `+6.59 dB` gain across all 5 variants (max peak -1.000 dBFS, 0 clipped); 70 float renders.
- **CPU build/tests:** `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release` — **4/4 passed** (`validation` 223.40 s, `vehicle_physics` 1.66 s, `visual_model` 8.39 s, `engine_operations` 8.02 s; total 241.47 s). No CUDA build/tests were run (no engine/CUDA code changed).
- **Zero-load V8 trace:** `build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phaseB-zero-load.csv` — `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` (exact).
- **New validation coverage (`tests/validation.cpp`, `audioPhaseBGentleCandidates`):** Phase A constant preservation; neutral default fields and default render bit-identity; exact composition of all four Phase B presets; spectral combo equals explicit resonance-gentle + attack-gentle with legacy dynamics; individual field overrides after a preset; all presets accepted and out-of-range/NaN overrides rejected; resonance-gentle deterministic/bounded and 420–445 Hz attenuation ordering `default > gentle > Phase A strong`; attack-gentle deterministic, equals explicit gain 7, injects less than gain 10 while active; dynamics-gentle deterministic, effective weight 0.75 without limiter, level-span ordering `default < gentle < Phase A weight 0.5`, limiter stabilization convergence toward legacy AGC; combo across engine topologies; all Phase B presets bound an overload.

## Reproduce and artifacts (ignored captures)

Run from the repo root (writes only ignored `captures/audio-phase-b/`):

```powershell
python scripts/audio_phase_b.py --exe build/release/kinetra_cli.exe --output captures/audio-phase-b --jobs 4 --threads 4
python scripts/audio_regression.py --exe build/release/kinetra_cli.exe --output captures/audio-phase-b/default-regression --audio-args=--audio-candidate --baseline tests/audio_baseline_candidate_v1.json --no-repeat --threads 4
./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phaseB-zero-load.csv
```

Artifact paths under `captures/audio-phase-b/`:

- **Float renders:** `float/default/<scenario>.wav`, `float/resonance-gentle/<scenario>.wav`, `float/attack-gentle/<scenario>.wav`, `float/dynamics-gentle/<scenario>.wav`, `float/spectral/<scenario>.wav` (14 scenarios each, stereo 48 kHz 32-bit float).
- **Matched stereo 16-bit listening pairs (listen first):** `listening/<candidate>/<scenario>-A-default.wav` and `-B-<candidate>.wav` for 4 candidates × 14 scenarios (56 pairs / 112 WAVs), where `<candidate>` is `resonance-gentle|attack-gentle|dynamics-gentle|spectral`.
- **Common-gain un-matched pairs (for dynamics/level listening):** `unmatched16/<candidate>/<scenario>-A-default.wav` and `-B-<candidate>.wav` (112 WAVs, one global +6.59 dB gain; do not independently normalize operating states within a dynamics sequence).
- **Reports/traces:** `phase-b-report.json`, `phase-b-summary.csv`, `phase-b-summary.md`, `metadata.json`, `pair-integrity.json`, `limiter-dynamics.json`, `resonance-sweep.json`, `combo-spectral-overlap.json`, `sample-rate-check/sample-rate-check.json`, `traces/<scenario>.csv`, `limiter-stems/<variant>/...`, `sweep-default/...`, `sweep-resonance-gentle/...`.

## What to listen for (Astra blind-pair protocol)

1. **Blind A/B:** hide file names and flip A/B order by coin per pair; use the matched `listening/` pairs for timbre (RMS-matched to <0.001 dB here; K-weighted loudness was not separately matched—verify within ≤~0.3 LU on headphones/monitors if possible). For dynamics use only the common-gain `unmatched16/` pairs across operating states; never independently normalize each state within a dynamics sequence. Do not listen to the combo first; judge the three gentle singles first (resonance-gentle → attack-gentle → dynamics-gentle), then decide whether any should be combined.
2. **Resonance-gentle vs default (`resonance-gentle/` matched pairs):** slow loaded sweeps 3000–5000 RPM and steady holds (`v8-hold2500/4000/7800`, `v8-single-hold4000`, `inline4/6-hold4000`, `boxer6-hold4000`). Listen for the tradeoff: honking/one-note 430 Hz dominance vs lost chest/hollow midrange, abrupt changes at harmonic crossings (e.g. orders crossing ~430 Hz), and whether the remaining coloration (sweep dominance still 10.3 dB) is desirable; some coloration is acceptable/desired. Also check the changed limiter character (`v8-limiter`, 8.4 Hz flutter).
3. **Attack-gentle vs default (`attack-gentle/` matched pairs):** idle ticking/continuous hiss at high RPM, cross-engine articulation (compare v8, v8-single, inline4, inline6, boxer6 holds; identical articulation across engines is a warning), and rapid-rev lift-off persistence (`v8-rapid-rev` gas-on, lift transition, post-lift, tail). Decide whether the 2 kHz/1–4 kHz lift reads as combustion/valve detail or as added noise/hiss.
4. **Dynamics-gentle vs default (`dynamics-gentle/` common-gain pairs):** compare full-load vs warm/cold idle and rapid-rev gas-on vs post-lift/tail as a level-matched-common-gain sequence; listen for restored load/rev dynamics vs over-loud idle/harshness, limiter-envelope flutter near 8.4 Hz and harmonics, and entry/exit gain recovery/pumping around the limiter engagement (1.7 s onward in `v8-limiter`). Matched pairs only for checking whether timbre changes; they intentionally hide the level spread.
5. **Spectral combo vs singles (`spectral/`):** after singles, check whether the combination gives balanced body and detail without excessive 2 kHz brightness or a hollow midrange; combo is expected to retain legacy dynamics, so add dynamics-gentle only later after spectral balance is selected.

## Caveats and residual risks

- No human listening or blind panel has been performed yet; this is preparation only, default remains unchanged. No Astra/OpenAI call was made.
- **Attack-gentle** is the same reduced-order burn-start noise-burst layer as Phase A at linear gain 7; it is not a new pressure-derived high-frequency source. Its 2 kHz-octave lift is still large at high load/RPM (steady +7.2 dB at hold7800 and +5.3 dB full-load) and needs listening for hiss/noise character and cross-engine articulation.
- **Resonance-gentle** is a gentler mode adjustment, not a full resonance fix: sweep peak dominance remains 10.26 dB (Phase A 7.39), narrow 420–445 Hz energy is -1.69..-4.14 dB, other octaves rise via AGC (whole max octave 0.90–3.08 dB; inline-4 largest at ~3.18 dB whole 1–4 kHz / +4.08 dB steady 1–4 kHz), and it shifts limiter envelope modulation toward 8.4 Hz (P95 2.807 dB vs default 2.544). Listen for honking vs hollow/chest loss and harmonic-crossing abruptness.
- **Dynamics-gentle** restores only a modest part of the physical level spread (full-load/idle +3.22 dB vs Phase A +9.28; rapid-rev gas-on/post-lift +1.01 vs +2.58), still makes idle/shutdown several dB quieter un-matched (true peak down to -14.8 dBFS) and slightly changes steady harmonic compression (steady 1–4 kHz -1.20..+0.11 dB). It is not a mastering/loudness-standard solution (absolute SPL/reference calibration P3-1 remains open).
- **Spectral combo** is not perfectly bitwise/linearly additive through legacy AGC: 2 kHz residual mean -0.39 dB (up to -1.40 dB) and 1–4 kHz residual mean -0.19 dB; verify by listening rather than adding measured single deltas. Limiter modulation is shifted toward 8.4 Hz as with resonance-gentle.
- **48/96 kHz** rate dependence of the legacy chain remains (all presets show multi-dB 96–48 matched octave shifts and ~0.8 dB RMS shift except dynamics-gentle ~2.1 dB); `--rate-hardening` remains explicit/opt-in.
- **Measurement limits:** true peak is a local 4x sinc estimate; limiter gain recovery is stem-derived under the deterministic identical source path and the `v8-limiter` trace ends with the limiter still cycling, so full exit settle is not observable; envelope modulation amplitudes depend on the 10 ms block/Hann FFT definition and should be compared consistently across variants.
- The installed `out/` desktop/CLI release was intentionally not rebuilt or modified in this pass (only `build/release` CPU build/tests were run; no CUDA build/tests, since no engine/CUDA code changed).
