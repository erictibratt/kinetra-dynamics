# Audio fidelity phase 2 experiments (2026-12-19, Agent 15)

This pass adds a staged, explicit, opt-in experiment set on top of the **current new standard** (`audioDefaultOptions()` = the conservative legacy-anchored chain, `--audio-candidate`). The user-approved standard remains the default and its PCM is byte-identical: all 12 scenarios in the 48 kHz matrix compare equal to `tests/audio_baseline_candidate_v1.json` (verified from the float renders' exact `float32 -> pcm16` conversion, 12/12 hashes), and the zero-load V8 `start` trace remains `3,963,205` bytes SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`. Comparisons below are against the current standard, never against `--audio-legacy`; `--audio-legacy` and `--audio-candidate-full` remain reproducible.

The independent analyst (Astra) observations addressed here were: (1) flat AGC level dynamics (warm idle louder than all high-RPM V8 cases) with a proposed 100/75/50/25 % gain-correction listening experiment from a common calibrated base gain; (2) a suspected 430-440 Hz resonance matching the dominant 1000->8000 RPM sweep peak and the procedural IR's 430 Hz mode; (3) weak mechanical/1-4 kHz detail and load-dependent intake; (4) hard-to-distinguish startup events, abrupt shutdown tail and limiter modulation; (5) inline-4 centered stereo identity. No engine physics/ECU/limiter coding, no third-party assets and no excluded road/wind/tire/cabin/binaural/HRTF/Doppler features were added.

## Options added (all neutral by default)

| Area | `AudioOptions` field | CLI flag (`kinetra_cli` and `kinetra_drive.exe`) | Default / range | Behavior |
|---|---|---|---|---|
| Dynamics | `agcCorrectionWeight` | `--agc-correction W` | `1.0`; `[0,1]` | Legacy mastering only: scales the legacy AGC gain correction in dB around `agcBaseGain`; effective gain = `agcBaseGain * (agcGain/agcBaseGain)^W`. `1.0` keeps the exact AGC path, `0.0` equals fixed gain at the base gain, intermediate values restore deterministic load dynamics. Safety `softLimit` unchanged. |
| Dynamics | `agcBaseGain` | `--agc-base-gain G` | `defaultExhaustStaticGain = 0.013`; positive finite | Shared calibrated base gain (same value calibrated for the fixed-gain candidate). Ignored bit-exactly when `W == 1.0`. |
| Resonance trial | `proceduralMode430GainDb` | `--modal-430-gain-db DB` | `0.0`; `[-24,12]` dB | Linear amplitude multiplier `10^(DB/20)` on the procedural IR's 430 Hz mode (the largest-amplitude mode, 1.0). Default leaves the IR identical. |
| Resonance trial | `proceduralMode430QScale` | `--modal-430-q-scale Q` | `1.0`; `(0.1,4]` | Multiplies the 430 Hz mode decay time (Q = `pi*f*decay`), default 1.0. |
| Detail layers | `mechanicalLayerGain`, `intakeLayerGain`, `turbulenceLayerGain`, `valveSeatGain` | `--mechanical-gain G` / `--mechanical-db DB`, `--intake-layer-gain G` / `--intake-layer-db DB`, `--turbulence-layer-gain G` / `--turbulence-layer-db DB`, `--valve-seat-gain G` / `--valve-seat-db DB` | all `1.0`; `[0,1000]` | Linear multipliers for the non-exhaust base mix and the valve-seat impulse component of the mechanical structural layer. `--intake-gain`/`--jet-gain` keep their original flow-noise meanings. |
| Load mix | `loadDependentIntakeMix`, `loadDependentMechanicalMix` | `--intake-load-mix on\|off`, `--mechanical-load-mix on\|off` | `false` | Apply the existing load curves (intake `0.35+0.65*load`, mechanical `0.75+0.25*load`) independently of flow-noise mode. Existing `loadDependentMix` + `stateDriven` coupling is unchanged. |
| Events tail | `shutdownTail` | `--shutdown-tail` | `false` | Opt-in state-gate smooth tail: keep pumping exhaust gate open until 30 RPM (instead of 450 RPM), then release with a raised-cosine-shaped linear fade over 0.80 s while the engine spins down/rings out and re-arm normally. Default keeps the existing 450 RPM / 0.15 s fade bit-exactly. |
| Diagnostics | `AudioStemFrames*` in `Acoustics::update` | `--stem-dir DIR` (CLI and drive path) | unset | Captures exact un-modified final plus `raw-exhaust` (bank0/bank1), `pre-ir`, `post-ir`, `post-mastering`, `base-mix` and `final-mix` stereo float WAVs in one pass without changing output; `scripts/audio_fidelity_diagnostics.py` uses `raw-exhaust`/`pre-ir` as pre-convolution bank signals. |
| Sweep control | — | `--scenario sweep-8000` | CLI scenario | V8 1000->8000 RPM governed sweep over 30 s (`--seconds 32` covers startup and full sweep); existing scenarios unchanged. |

`audio_diag` gains additive fields (`agc_weight`, `agc_base`, `modal430_db`, `modal430_q`, `mech_layer`, `intake_layer`, `turbulence_layer`, `valve_seat`, `load_mix_intake`, `load_mix_mechanical`, `shutdown_tail`); desktop log adds additive `audio_agc_weight`, `audio_modal430_db`, `audio_modal430_q`, `audio_mechanical_layer`, `audio_intake_layer`, `audio_turbulence_layer`, `audio_valve_seat`, `audio_shutdown_tail`. Existing log keys, controls and baselines are preserved.

## Stage 1: dynamics / gain-regulation experiments

Variants: **A = standard** (`--audio-candidate`, weight 1.0); **B = `dyn-75`** (0.75); **C = `dyn-50`** (0.50); **D = `dyn-25`** (0.25). All use the common base gain `0.013` (`defaultExhaustStaticGain`), deterministic processing and the existing safety soft limiter. `scripts/audio_fidelity.py --stage dynamics` rendered the full 12-scenario matrix as stereo 48 kHz 32-bit float WAVs (48 runs) and exported:

- Float-domain RMS-matched stereo 16-bit TPDF-dithered listening pairs vs current standard (`--audio-fidelity` report pair gains), 36 pairs (72 WAVs): `captures/audio-fidelity-phase2/listening/<dyn-75|dyn-50|dyn-25>/<scenario>-A-standard.wav` and `<scenario>-B-<variant>.wav`.
- Common-gain un-matched stereo 16-bit renders using **one global gain (+4.15 dB)** for the whole dynamics matrix (computed from the maximum peak across all variants/scenarios, -1 dBFS ceiling), 72 WAVs: `captures/audio-fidelity-phase2/unmatched16/<variant>/<scenario>-A-standard.wav` and `<scenario>-B-<variant>.wav`.
- Exact un-matched float renders: `captures/audio-fidelity-phase2/float/<standard|dyn-75|dyn-50|dyn-25>/<scenario>.wav`; report: `captures/audio-fidelity-phase2/dynamics-report.json`.

Reproduce from the worktree:

```powershell
python scripts/audio_fidelity.py --exe build/agent15-cpu/kinetra_cli.exe `
  --output captures/audio-fidelity-phase2 --stage dynamics --threads 4 --jobs 4
```

### Dynamics measurements (unmatched common reference; standard values match Astra's review)

| Scenario | Last-second / named window RMS dBFS: A standard | B `dyn-75` | C `dyn-50` | D `dyn-25` | A / B / C / D LUFS at that window |
|---|---:|---:|---:|---:|---|
| `v8-warm-idle` last 1 s | -14.70 | -21.09 | -27.49 | -33.92 | -15.02 / -21.39 / -27.74 / -34.12 |
| `v8-hold2500` last 1 s | -16.75 | -21.29 | -25.81 | -30.32 | -14.64 / -19.18 / -23.70 / -28.21 |
| `v8-hold4000` last 1 s | -16.17 | -17.60 | -19.01 | -20.40 | -13.85 / -15.28 / -16.69 / -18.08 |
| `v8-hold7800` last 1 s | -16.98 | -17.10 | -17.20 | -17.30 | -14.40 / -14.52 / -14.62 / -14.72 |
| `v8-limiter` last 1 s | -17.37 | -18.34 | -19.16 | -19.83 | -15.04 / -16.04 / -16.88 / -17.58 |
| `v8-full-load` last 1 s | -17.53 | -17.87 | -18.21 | -18.53 | -14.93 / -15.28 / -15.61 / -15.93 |
| `boxer6-hold4000` last 1 s | -16.01 | -16.41 | -16.80 | -17.19 | -13.79 / -14.20 / -14.59 / -14.98 |
| `inline4-hold4000` last 1 s | -14.57 | -18.84 | -23.02 | -27.00 | -12.27 / -16.56 / -20.75 / -24.78 |
| `v8-rapid-rev` gas-on 1.5-1.8 s | -17.01 | -17.34 | -17.58 | -17.75 | -14.52 / -14.84 / -15.08 / -15.24 |
| `v8-rapid-rev` post-lift 2.0-2.5 s | -16.51 | -18.75 | -20.92 | -23.00 | -14.26 / -16.52 / -18.69 / -20.78 |
| `v8-rapid-rev` tail 3.0-4.0 s | -16.75 | -19.88 | -22.92 | -25.87 | -14.42 / -17.56 / -20.60 / -23.55 |
| `v8-shutdown` pre-cut 1.2-1.5 s | -14.79 | -20.69 | -26.57 | -32.41 | -13.76 / -19.68 / -25.57 / -31.42 |

| Derived balance (unmatched) | A standard | B `dyn-75` | C `dyn-50` | D `dyn-25` |
|---|---:|---:|---:|---:|
| Full-load minus warm-idle last-second RMS dB | -2.84 | +3.22 | **+9.28** | +15.39 |
| Full-load minus warm-idle last-second LUFS dB | +0.09 | +6.11 | **+12.14** | +18.19 |
| Rapid-rev gas-on minus post-lift RMS dB | -0.51 | +1.42 | +3.34 | +5.26 |
| Rapid-rev gas-on minus tail RMS dB | -0.26 | +2.54 | +5.34 | +8.12 |
| Max peak dBFS across 12 scenarios | -7.64 | -8.02 | -7.27 | -5.15 |
| Max crest dB | 11.02 | 11.40 | 13.66 | 15.92 |
| Clipped frames | 0 | 0 | 0 | 0 |
| Soft-limiter knee / clipping | not engaged | not engaged | not engaged | max mastered peak 0.607 < 0.82 knee |
| Limiter 10 ms RMS P95-P5 settled dB | 2.54 | 3.50 | 5.20 | 6.88 |

Interpretation: the weighting restores physical level dynamics monotonically and keeps the existing timbre/waveform chain; peak margins remain safe with zero clipping and no soft-limiter engagement in the tested matrix (worst `dyn-25` mastered peak `0.607`, `boxer6-hold4000`, below the 0.82 knee; worst output peak `-5.15 dBFS`). The exploratory listening brackets from Astra are met by **C (`dyn-50`)** for full-load vs idle (`+9.28 dB RMS`, `+12.14 dB LUFS`) and gas-on/off (`+3.34 dB` on/post-lift), while **D (`dyn-25`)** is more aggressive (`+15.39 dB` full/idle, `+5.26 dB` gas on/off) and raises limiter modulation above the 6 dB guideline (`6.88 dB`). `dyn-75` is a conservative step. Matched-octave deltas vs standard grow because a whole-file level match no longer matches the instantaneous gain envelope; use the matched pairs for timbre/character listening and the `unmatched16` common-gain files for dynamics listening. No dynamics variant was made default.

## Stage 3 (early): start/shutdown/limiter diagnostics and opt-in shutdown tail

`python scripts/audio_fidelity_diagnostics.py --exe build/agent15-cpu/kinetra_cli.exe --output captures/audio-fidelity-phase2 --mode events --threads 4 --jobs 4` writes `captures/audio-fidelity-phase2/events/events-report.json` and per-run stems/traces.

- **Startup (`v8-start`, standard):** trace RPM first exceeds 750 at `0.180 s`. Raw exhaust source is active from `t=0`; the base/non-exhaust mix becomes audible at `0.11 s` (above -60 dBFS); mastered exhaust emerges at `0.36 s` (-60) / `0.38 s` (-40), consistent with the state-gate hold (0.18 s after catch) then 0.28 s fade. The starter/cranking phase is therefore gated out of the exhaust by design while base mechanical/turbulence noise leaks in before catch; starter motion, first combustion catch and first self-sustaining cycle are not separately distinguishable in the audio as events. The read-only engine flags (`starterActive`, `running`, `fuelEnabled`, per-cylinder `cylinderSpark/Fueling/Burning`) already expose these events, so no engine field/physics change was needed; a future opt-in could add a dedicated low-level starter/cranking acoustic layer and event markers without altering the default (not implemented in this pass because it needs a new physically calibrated source model and listening validation).
- **Shutdown standard:** last 10 ms envelope above -60 dBFS is at `2.32 s`; the steepest 10 ms fall is `26.66 dB` at `2.33 s`; 2.2-2.7 s span is `110.51 dB`; levels at 2.2/2.4/2.7/3.0 s are -13.83 / -91.44 / -126.39 / -154.44 dBFS. This matches the 450 RPM gate stop plus 0.15 s linear fade landing around 2.32 s and cutting the mechanical/modal spin-down tail.
- **Opt-in `--shutdown-tail`:** the same render keeps the state gate open through the actual run-down to 30 RPM and shapes a smooth 0.80 s release. Last above -60 dBFS moves to `2.93 s` (above -50 at `2.83 s`); steepest 10 ms fall drops to `11.44 dB` (at the final tail release near 3.34 s); 2.2-2.7 s span is `46.08 dB`; levels at 2.2/2.4/2.7/3.0 s are -12.57 / -21.68 / -43.36 / -67.80 dBFS. RMS changes from -19.92 to -19.39 dBFS, peak -8.89 to -7.68 dBFS, zero clipping, gate sample delta bounded below 0.01 in validation, re-arm preserved. Default output is unchanged unless `--shutdown-tail` is explicitly supplied.
- **Limiter (`v8-limiter`, standard):** engine trace has 55 `limiter` flag transitions = 27 on/off cycles over 5 s, mean full-cycle period `0.11841 s` = **8.445 Hz** (on-time about 0.099 s, off about 0.019 s). The audio 10 ms envelope's strongest modulation peak is at `16.80 Hz`, exactly twice the limiter flag cycle (the periodic cut/resume transient shape), confirming the ~8.4 Hz modulation follows the physical engine limiter flag rather than an audio gate artifact. No limiter/ECU strategy was changed; the dynamics variants change AGC correction and therefore envelope depth (`limiter P95-P5` in the table above).

## Stage 1: resonance / topology diagnostic sweep and opt-in modal trial

`python scripts/audio_fidelity_diagnostics.py --exe build/agent15-cpu/kinetra_cli.exe --output captures/audio-fidelity-phase2 --mode sweep --threads 4` rendered V8 `--scenario sweep-8000` (32 s, 48 kHz float) with `--stem-dir` and trace. Outputs: `captures/audio-fidelity-phase2/sweep/{final.wav,stems/*.wav,sweep.csv,sweep-windows.csv,sweep-transfer.csv,sweep-analysis.svg,sweep-report.json}`.

### Resonance finding

The procedural 23-mode IR in `src/audio.cpp` has a 430 Hz mode with the largest amplitude (`1.000`) and `decay = 0.015 s`, i.e. `Q = pi * 430 * 0.015 = 20.26`; nearby modes are 326 Hz (0.164, decay 0.010), 565 Hz (0.141, 0.006), 634 Hz (0.563, 0.010), 702 Hz (0.483, 0.008). The frequency-dependent transfer from the sweep (64 averaged 8192-point windows, post-IR / pre-IR power response, per-bank stems) peaks at **433.6 Hz with +43.19 dB**, while the neighboring bands average **+29.66 dB** at 280-360 Hz and **+25.89 dB** at 560-760 Hz: the 430 Hz mode adds about 13-17 dB over adjacent regions of the procedural-IR response. Bins 421.9-445.3 Hz are +39.9 to +43.2 dB, rising sharply from +35.9 dB at 410 Hz and falling to +34.9 dB at 463 Hz.

The sweep's final-mix order tracking shows the same fixed-frequency lock across multiple crank orders: windows in the 3000-4000 RPM band have mean 420-440 Hz energy fraction **15.6 %** (max **75.5 %**; at 3984 RPM top bin 433.6 Hz, 6.53 order, 75.5 % band share), 4000-5000 RPM mean **22.8 %** (max **82.2 %**; 4717 RPM top 433.6 Hz, 5.52 order), 6000-7000 RPM mean 11.6 % (max 47.4 %; 6424 RPM top 427.7 Hz, 4.00 order), 7000-8000 RPM mean 7.7 % (max 35.2 %). Away from orders crossing ~430 Hz the top bin returns to shaft orders (e.g. 3656 RPM top 246.1 Hz, 4.04 order). The suspected 430-440 Hz resonance is therefore confirmed as the procedural IR's dominant 430 Hz mode acting on orders that pass through it (6.5 order near 4000 RPM, 10.5 order near 2500 RPM, 4th firing harmonic at 6400 RPM and boxer/inline4 400 Hz), not a single RPM-specific topology artifact. The sweep stem levels also show the base non-exhaust mix (`base-mix` RMS -38.39 dBFS) is ~21.7 dB below the final mix (-16.71 dBFS) and `post-mastering` is -16.70 dBFS (all raw/pre-IR/post-IR stems are un-normalized internal bank floats before spatial/AGC scaling; `post-mastering`/`base-mix`/`final-mix` are stereo ear signals).

### Opt-in modal trial (all neutral by default)

`python scripts/audio_fidelity.py --exe build/agent15-cpu/kinetra_cli.exe --output captures/audio-fidelity-phase2 --stage resonance --scenario v8-hold2500 --scenario v8-hold4000 --scenario boxer6-hold4000 --scenario inline4-hold4000 --threads 4 --jobs 4 --reuse` rendered 5 variants vs the current standard on the four 4000/2500 RPM resonance cases (report `captures/audio-fidelity-phase2/resonance-report.json`; matched pairs `listening/modal430-*/<scenario>-A-standard.wav`/`-B-<variant>.wav`, common-gain un-matched 16-bit `unmatched16/modal430-*/...`, float `float/modal430-*/...`; per-matrix common gain +7.09 dB). `--modal-430-gain-db` scales the mode amplitude; `--modal-430-q-scale` scales its decay/Q.

| Variant | Max \|matched 420-445 Hz band Δ\| dB | Range of matched 420-445 Hz Δ dB across 4 scenarios | Max matched octave Δ dB | Max \|unmatched RMS Δ\| dB | Clipping |
|---|---:|---:|---:|---:|---:|
| `modal430-gain-m1p5` | 1.23 | -1.20..-0.60 | 1.42 | 0.17 | 0 |
| `modal430-gain-m3` | 2.73 | -2.73..-1.39 | 2.95 | 0.33 | 0 |
| `modal430-q85` | 0.85 | -0.85..-0.20 | 0.55 | 0.14 | 0 |
| `modal430-q75` | 1.57 | -1.57..-0.41 | 1.01 | 0.24 | 0 |
| `modal430-gain-m3-q75` | 4.27 | -4.27..-1.94 | 3.60 | 0.44 | 0 |

Specifically at V8 4000 RPM the standard 420-445 Hz level is -24.72 dBFS; the matched change is -0.65 dB (`-1.5 dB` mode gain), -1.40 dB (`-3 dB`), -0.62 dB (`Q 0.85`), -1.16 dB (`Q 0.75`) and -2.87 dB (combined). The legacy AGC leveler compensates part of the removed modal energy by raising gain, so the net band reduction is smaller than the mode-gain change and overall unmatched RMS/crest barely move. The 430 Hz mode is clearly identifiable and the options give a cautious, reversible continuum; no resonance change was made default because the current standard's body/timbre was user-approved and listening of the opt-in pairs is still required. The sweep is also saved as pure-stdlib SVG/CSV for further order/resonance review.

## Stage 2: layer / detail experiments

Individual layers are exported with the existing `--layer exhaust|intake|mechanical|turbulence` solo switch plus the new stems (`--stem-dir`), and the new gains/flags let the mechanical base mix and load-dependent intake/mechanical curves be varied without changing the default. `python scripts/audio_fidelity_diagnostics.py --exe ... --output captures/audio-fidelity-phase2-layers --mode layers --threads 4 --jobs 3` rendered, for `v8-warm-idle`, `v8-hold2500` and `v8-hold4000`, the standard final with stems, the four layer solos, and mechanical solos with `--mechanical-db 3`, `--mechanical-db 6` and `--valve-seat-gain 0`. `python scripts/audio_fidelity.py --exe ... --output captures/audio-fidelity-phase2-layers --stage layers --scenario v8-warm-idle --scenario v8-hold4000 --scenario v8-rapid-rev --threads 4 --jobs 2 --reuse` rendered the full-mix layer variants vs current standard (report `captures/audio-fidelity-phase2-layers/fidelity-report.json`, layer diagnostics `captures/audio-fidelity-phase2-layers/layers/layers-report.json`; A/B paths under `captures/audio-fidelity-phase2-layers/listening/<variant>/`, common-gain `unmatched16/<variant>/` with +6.96 dB matrix gain, exact `float/<variant>/`).

### Layer contribution measurements (stereo ear RMS, unmatched relative to that scenario's standard final)

| Scenario (standard final RMS dBFS) | `post-mastering` / `base-mix` dBFS (base minus mastered) | Solo exhaust | Solo intake | Solo mechanical | Solo turbulence | Mech solo `+3 dB` rel | Mech solo `+6 dB` rel | Valve-seat removal Δ dB (mech solo) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `v8-warm-idle` (-15.17) | -15.15 / -62.07 (-46.92) | +0.02 dB | -79.33 dB | -46.91 dB | -140.91 dB | -43.91 dB | -40.91 dB | 0.0002 |
| `v8-hold2500` (-17.33) | -17.30 / -51.54 (-34.23) | +0.03 dB | -51.73 dB | -34.83 dB | -92.46 dB | -31.83 dB | -28.83 dB | 0.0004 |
| `v8-hold4000` (-17.01) | -17.00 / -44.26 (-27.26) | +0.01 dB | -29.37 dB | -30.19 dB | -73.97 dB | -27.19 dB | -24.19 dB | 0.0009 |

Full-mix variant effects vs standard (unmatched common reference, all variants zero clipping): `mech-p3` and `mech-p6` change overall RMS by only `-0.019..+0.003 dB` (max matched octave delta 0.11 dB at 125 Hz in `v8-rapid-rev`); `mech-intake-loadmix`, `intake-loadmix` and `mech-loadmix` change overall RMS by `-0.005..+0.005 dB` with max matched octave delta 0.06 dB. The mechanical layer's own 1-4 kHz energy is weak even before comparing it to exhaust: at 4000 RPM the standard mechanical solo octave levels are 250 Hz `-47.7`, 500 Hz `-66.3`, 1 kHz `-72.6`, 2 kHz `-108.7`, 4 kHz `-120.5 dBFS`; `+6 dB` raises each octave by 6 dB but leaves the magnitude spectrum dominated by low frequencies. The valve-seat impulse contributes `<0.001 dB` to the mechanical solo under this excitation (its gain control is wired and testable, but the reduced-order seat impulse is negligible in the current mix). Turbulence is 74-141 dB below the final mix because the current intake velocities and synthetic turbulence scale are very small.

Recommendation for the 1-4 kHz mechanical/valve/intake deficit: +3/+6 dB mechanical gain alone cannot close the measured ~5 dB 1-4 kHz gap because the existing base layers are tens of dB below the AGC-mastered exhaust and have almost no 1-4 kHz energy; do **not** keep turning generic gain up blindly. Next controlled step should add an opt-in calibrated mechanical/valve-seat/intake source or base-layer level calibration (roughly +25..+40 dB relative to the current base mix for audible contribution, with explicit 1-4 kHz shaping from the structural/valve model, or shared level regulation instead of fixed 0.016 scale) and listen to A/B pairs against the new standard. The new gain/load-mix options remain useful for that calibration and are default-neutral.

## Tests, parity and performance

- **Validation additions (`tests/validation.cpp`, `audioFidelityExperiments`):** rejects negative/over-one/NaN AGC correction weight, non-positive base gain, out-of-range/NaN 430 Hz gain or Q scale, negative/non-finite layer and valve-seat gains; checks `audioDefaultOptions()` retains all neutral fidelity defaults and deterministic repeats; checks AGC weight 1 ignores `agcBaseGain` bit-exactly, weight 0 matches calibrated fixed gain bit-exactly, amplitude-step transfer ratio scales monotonically (`0.0004 / 1.505 / 3.010 / 4.515 / 6.021 dB` for weights `1.0 / 0.75 / 0.5 / 0.25 / 0.0`; ideal dB interpolation at weights 0.5/0 is matched within 0.7/0.2 dB), and every dynamics weight stays bounded below the soft limiter asymptote (`overload peak 0.970000029`, no clipping) under a 1e8 pressure overload; checks procedural 430 Hz gain and Q trials are deterministic, distinct from standard, bounded, and neutral defaults preserve standard output bit-for-bit; checks mechanical/intake/turbulence gain linearity (2× gain -> 2.000/1.9997/2.000 RMS ratio), valve-seat isolation, zero mechanical mute, independent intake/mechanical load curves (`0.3498..0.9994`, `0.7496..0.9994`) and that legacy load-mix coupling remains inert without state noise; checks stem capture leaves final audio bit-identical and exposes finite non-zero stage/layer signals with `finalMix` matching output; checks `shutdownTail` continuity (sample gate delta ≤0.01), extended gate (`0.4687` at 1.9 s vs `0` default), audible tail RMS `0.003286` vs `0` default, eventual off, re-arm behavior and repeat determinism.
- **CPU tests (final build, 4-thread runs):** `ctest --test-dir build/agent15-cpu` **2/2 passed** — `validation` **190.31 s**, `engine_operations` **7.05 s** (total 197.38 s; only pre-existing `engine.cpp` C4324 and `validation.cpp` line 781 narrowing warnings).
- **CUDA tests (arch 86, final build):** `powershell -File scripts/build.ps1 -ToolchainRoot "C:\Users\Eric Tibratt\Documents\ChatGPT\Fluid Sim 3D\.tools" -Cuda -Test -BuildDirectory build/agent15-cuda` **4/4 passed** — `validation` **197.59 s**, `engine_operations` **8.78 s**, `cuda_parity` **0.29 s**, `cuda_engine_conservation` **14.80 s** (total **221.47 s**); same pre-existing warnings only. No CUDA engine code changed; existing read-only event-flag parity tests remain passing.
- **Default preservation:** current new-standard 12/12 scenario PCM matches `tests/audio_baseline_candidate_v1.json` exactly (`float32 -> pcm16` conversion of the un-matched standard float renders, verified 12/12 hashes; e.g. `v8-start` `F562FB24...FD2F58`, `v8-warm-idle` `8AF83634...AADA16`). `--audio-legacy` `v8-start` 16-bit hash `9A8BF412...F13E28A9` and `--audio-candidate-full` `v8-start` 16-bit hash `2D1C67EF...BCB435A` match their committed baselines (`tests/audio_baseline_v1.json`, `tests/audio_baseline_candidate_full_v1.json`). Determinism is covered by exact synthetic repeat checks for the current standard and new modal/tail paths in validation, and by the 12/12 standard baseline hashes; the rendered matrices show 0 clipped frames.
- **Zero-load V8 trace (2.4 s, 4 threads):** `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` — unchanged.
- **Audio CPU cost (sequential release CPU build, 4 threads, V8 dyno-hold 4000 RPM 3.5 s, host otherwise lightly loaded):** three runs gave `audio_s = 0.2369 / 0.2372 / 0.3024 s`, median `0.2372 s` (`0.0678 s/sim s`) including the new default diagnostics/options; the documented phase-1 conservative median was ~`0.204 s` (`0.0584 s/sim s`), so the unchanged convolution chain remains the dominant cost and well within the ~0.10 s/sim-s budget. (Wall time varied 3.75-5.79 s due shared-host activity; no renderer involvement.)
- **A/B artifact integrity check:** phase-2 root has **56 stereo level-matched 16-bit pairs** (36 dynamics + 20 resonance; 112 listening WAVs) with max pair RMS mismatch **0.0000 dB**, max peak **-1.282 dBFS**, and **112 common-gain un-matched 16-bit files** with max peak **-1.000 dBFS** and **0 clipped samples**; layers root has **15 pairs** (30 listening WAVs) with max RMS mismatch 0.0000 dB/max peak -7.967 dBFS and **30 unmatched16 files** (max peak -1.000 dBFS, 0 clipped). All files read back as stereo 48 kHz/16-bit; exact float renders retained for every variant/scenario (phase-2: dynamics 4×12 + resonance 6×4; layers: 6×3).

## Artifact index and reproduce commands

- Stage 1 dynamics A/B pairs: `captures/audio-fidelity-phase2/listening/dyn-75|dyn-50|dyn-25/<scenario>-A-standard.wav` / `-B-<variant>.wav` (stereo 16-bit, float-domain matched, max -1 dBFS).
- Stage 1 dynamics common-gain un-matched 16-bit: `captures/audio-fidelity-phase2/unmatched16/<variant>/<scenario>-A-standard.wav` / `-B-<variant>.wav` (one +4.15 dB global gain for all 12 scenarios/variants).
- Exact float renders: `captures/audio-fidelity-phase2/float/<variant>/<scenario>.wav`; reports `dynamics-report.json`, `fidelity-report.json`, `metadata.json`.
- Sweep artifacts: `captures/audio-fidelity-phase2/sweep/{final.wav,stems/*.wav,sweep.csv,sweep-windows.csv,sweep-transfer.csv,sweep-analysis.svg,sweep-report.json}`.
- Events artifacts: `captures/audio-fidelity-phase2/events/{start,shutdown-standard,shutdown-shutdown-tail,limiter}/...` and `events-report.json`.
- Layer artifacts: `captures/audio-fidelity-phase2-layers/layers/...`, `captures/audio-fidelity-phase2-layers/listening|unmatched16|float/...`.

## Limitations and proposed next steps

- No human listening of the new phase-2 pairs yet; all variants stay opt-in until the user listens to the matched pairs and common-gain un-matched dynamics files. `dyn-50` is the closest exploratory match to the proposed full-load/idle and gas-on/off brackets, with `dyn-75` conservative and `dyn-25` aggressive/limiter-modulating.
- Common base gain `0.013` is the existing fixed-gain calibration; other base gains would shift absolute variant loudness while preserving relative dynamics scaling. The legacy `AudioOptions{}` defaults, `--audio-legacy` and `--audio-candidate-full` remain unchanged.
- Sweep/layer/event conclusions are reduced-order/model measurements, not calibrated absolute-SPL or psychoacoustic panel results; external synchronized R8 recordings, reference microphone geometry and blind listening remain P3-1 gaps.
- Excluded features (road/wind/tire noise, body/cabin/tunnel/reverb, binaural/HRTF/Doppler, new driver assists) were not added; inline-4 stereo remains the physically centered single-bank source (identical channels) with no fake widening.

## Coordinator integration verification (2026-12-19)

- Merged Agent 15 (`f5c3f15`) into `master`; current new-standard default PCM remains unchanged and byte-identical to `tests/audio_baseline_candidate_v1.json`; all experiment options are neutral by default.
- CPU `scripts/build.ps1 -Test`: **2/2 passed** (`validation` 216.98 s, `engine_operations` 8.76 s, total 225.75 s).
- CUDA `scripts/build.ps1 -Cuda -Test -Install`: **4/4 passed** (`validation` 264.31 s, `engine_operations` 12.52 s, `cuda_parity` 0.25 s, `cuda_engine_conservation` 9.72 s, total 286.81 s); installed combined `out/` release binaries (`out/kinetra_drive.exe` 2,873,856 bytes).
- Installed default CLI diagnostics (`--engine v8 --scenario warm-idle --seconds 1 --threads 4 --audio --audio-diagnostics`): `mastering=legacy gate_mode=state propagation=path noise=legacy source=runner exhaust_ir=procedural notches=hf directivity=0 rate_hardening=0 load_mix=0 agc_weight=1 agc_base=0.013 modal430_db=0 modal430_q=1 mech_layer=1 intake_layer=1 turbulence_layer=1 valve_seat=1 load_mix_intake=0 load_mix_mechanical=0 shutdown_tail=0`, 48,000 frames, 0 clipped.
- Installed opt-in dynamics sanity (`--agc-correction 0.5`): `agc_weight=0.5`, 0 clipped; output RMS changes as expected (`0.0299` vs default `0.1058` for the 1 s warm-idle render).
- V8 zero-load `start` trace (2.4 s, 4 threads): `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` ? unchanged.
- Preview listening page for the staged experiments: `https://raw.githack.com/erictibratt/kinetra-dynamics/audio-ab-preview/preview/audio-phase2/index.html` (separate preview branch; not merged into `master`). No experiment variant was promoted to default; `--audio-legacy` and `--audio-candidate-full` remain reproducible.
