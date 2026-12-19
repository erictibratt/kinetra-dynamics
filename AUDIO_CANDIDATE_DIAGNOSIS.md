# Audio candidate diagnosis and conservative repair (2026-12-19, Agent 14)

User listening verdict on the phase-1 level-matched pairs: **"Legacy låter bra. Candidate låter riktigt dålig."** The legacy chain remains byte-identical and selectable with `--audio-legacy`; after the user listened to the corrected stereo A/B pairs and judged the conservative preset better, `audioDefaultOptions()` now makes the conservative preset the default for the drive app, CLI and bench. The old experimental composite is preserved explicitly as `--audio-candidate-full`; `--audio-candidate` now selects a conservative, legacy-anchored repair (`audioCandidateOptions()`).

## Decision summary

- **Legacy (`--audio-legacy`):** unchanged audio chain, unchanged 12-scenario WAV hashes (`tests/audio_baseline_v1.json`) and unchanged zero-load V8 trace (`3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`).
- **Conservative `--audio-candidate` (`audioCandidateOptions()`):** legacy AGC mastering, runner pressure source, procedural modal IR, legacy flow noise/modulation, both order notches, no directivity, no `rateHardening` output-LP change; **only** the state startup/shutdown gate and temperature/path-resolved propagation (including inline-4 ghost-bank removal). It is bit-identical to explicit `--gate state --propagation path` at 48 kHz.
- **Experimental `--audio-candidate-full` (`audioCandidateFullOptions()`):** the exact rejected phase-1 composite (fixed gain, state gate, path propagation, state flow noise/load mix, outlet radiation, dry IR, directivity, outlet gain 0.02, rate hardening). Its v8-warm-idle WAV hash reproduces the committed full candidate baseline exactly.
- **New explicit controls:** `--audio-candidate-full`, `--rate-hardening`, `--load-mix on|off`, `--wav-f32` (32-bit float stereo WAV export) in CLI and drive app. `src/audio.cpp` decouples 48/96 hardening from all other feature flags via `AudioOptions::rateHardening` (default false).

## A/B export correction (including Astra findings)

The phase-1 listening pairs were mono 16-bit files written by the old `write_matched_pair()`. That helper did **not** boost the candidate by +46 dB: it computed a common target from the quieter adjusted clip and scaled **both** clips down. At warm idle the candidate's 16-bit render is already -61 dBFS RMS (about 28 LSB RMS), so the old pair pushed legacy down to that quiet level (~111 unique legacy PCM values vs ~322 candidate values) and quantized both with grit. The candidate's timbre and dynamics defects remain present at matched high levels (verified below), so this was an aggravating export defect, not the sole cause.

The repaired export is `scripts/audio_isolation.py` + CLI `--wav-f32`:
1. Every render is written as stereo **32-bit float** WAV (no 16-bit level loss; `--wav-f32`).
2. Stereo RMS level matching and the -1 dBFS pair peak ceiling are computed in the float domain; both pair channels share the matched target RMS.
3. Listening pairs are written as stereo 16-bit PCM with deterministic TPDF dither, strictly after gain application. A quiet 16-bit render is never amplified post-quantization.
4. The un-matched 32-bit float renders are retained under `float/<variant>/<scenario>.wav` for full dynamics comparison.
5. The legacy `scripts/audio_regression.py --matched-audio` / `scripts/audio_ab_report.py` mono helper is retained only for old metric tooling and documented as superseded for listening.

Final ignored files (worktree):
- Stereo level-matched pairs: `captures/audio-ab-isolation-final/listening/<variant>/<scenario>-A-legacy.wav` and `<scenario>-B-<variant>.wav`.
- Conservative candidate pairs (listen first): `captures/audio-ab-isolation-final/listening/candidate-safe/<scenario>-A-legacy.wav` and `<scenario>-B-candidate-safe.wav`; rejected composite control: `.../listening/candidate-full/<scenario>-A-legacy.wav` and `-B-candidate-full.wav`.
- Un-matched 32-bit float renders: `captures/audio-ab-isolation-final/float/<variant>/<scenario>.wav` (including `float/legacy/<scenario>.wav` and `float/candidate-safe/<scenario>.wav`).
- Objective report: `captures/audio-ab-isolation-final/isolation-report.json`.
- Variants in that directory: `legacy`, `mastering-fixed`, `gate-state`, `propagation-path`, `noise-state`, `noise-state-nomix`, `source-outlet-procedural`, `dry-ir`, `source-outlet-dry`, `directivity`, `notches-none`, `rate-hardening`, `combo-gate-path`, `candidate-safe`, `candidate-full`.

## Root causes found in the code (base `1482e5c`)

### 1. Coupled `legacyChain_` secretly changed filtering for every option

In base `src/audio.cpp` (`initialize`, ~line 466) `legacyChain_` was a conjunction of all feature defaults. Selecting **any** single flag switched the non-legacy branch: fixed decimator cutoff, rate-normalized structural modes, time-based seat decay, deterministic noise grid and an **18 kHz output lowpass instead of the legacy 0.45×sample-rate (21.6 kHz at 48 kHz)**. Thus even `--gate state` or `--propagation path` changed high-frequency filtering; single-feature A/B did not isolate one feature.

Fix: `AudioOptions::rateHardening` (default false) now controls only the 48/96 filter/mode/seat-decay normalization; `--rate-hardening` selects it explicitly, `--audio-candidate-full` enables it, and legacy/default or single features leave the 48 kHz chain unchanged. Added tests verify default bit-identical legacy output and independent selectability.

### 2. Legacy mastering + state gate permanently muted the exhaust

`updateStartupGate()` updates `candidateGate_`, not `runGate_`. Base `src/audio.cpp` (~line 1229) had separate mastering branches, and the `legacyMastering` branch multiplied the mastered exhaust by `runGate_` (still 0) even when `startupGate == state`. Result: `--gate state` with `mastering=legacy` rendered about `-62 dBFS` RMS instead of `-15 dBFS` despite diagnostics reporting `gate=1 gate_state=running` (confirmed by direct CLI run before the fix). The rejected full candidate used fixed mastering, so it did not hit this branch, but any conservative combination would have been silent.

Fix: one combined legacy/fixed post-mastering path now applies optional order notches per `notchHalfOrder`/`notchFirstOrder` and multiplies by `stateGate ? candidateGate_ : runGate_`. Regression tests cover legacy mastering + state gate, the `{legacy,fixed,raw} × {legacy,state}` running/cranking matrix, and legacy-mastering notch toggles.

### 3. Other gate/notch/exports defects fixed

- `--notches none/half/first` was ignored under legacy mastering (both notches always applied); fixed and tested.
- State gate faded exhaust to silence immediately at ignition-off while the engine still spun down (shutdown pair too short/quiet vs legacy); it now keeps pumping exhaust audible while `rpm >= gateStopRpm` (450 RPM), then fades and re-arms after engine stop. Tests updated.
- `WavWriter` supports `--wav-f32`; `audio_regression.py`/`audio_ab_report.py` old mono pair writer documented as superseded for listening.

### 4. Path propagation / outlet-radiation delay semantics

- For `source=runner` + `propagation=path`, duct travel time is applied as `(exhaustRunnerLength + exhaustTailLength) / sqrt(gamma R T_exhaust)`. Measured diagnostics: legacy constant 343.2 m/s gives `travel0_s=0.004604`, `travel1_s=0.005054` on V8; path mode gives `0.003442/0.003892` at warm idle and `0.002384/0.002834` at 4000 RPM hold (~660 m/s hot gas); validation checks `L/c(T)` within 1 %, temperature scaling and path-length scaling.
- For `source=outlet-radiation`, the source is defined at the **tailpipe exit**, so runner+tail duct flight time is intentionally zero (`travel0_s=0`, `travel1_s=0.00045` bank offset); the listener direct/ground spatial path delays still apply (V8 ~1.65 m/343 m/s, independent of duct temperature). This is now explicitly commented and regression-tested. Consequently `--propagation path` adds no duct-delay change when combined with `outlet-radiation` (as in the rejected full preset); the conservative preset uses `runner`, where path delay is active.
- Under `legacyChain` decoupling, `--gate state` / `--propagation path` single-feature renders now differ from legacy only by gate behavior/travel time (all V8 steady-state octave bands 0.00 dB for gate and ≤1.59 dB for path time-alignment effects; inline-4 changes more from the intentional centered single-bank source).

### 5. Why the full composite sounded bad (culprit isolation)

The full composite stacked five independent large deviations:

| Feature (alone on legacy) | Timbre / spectral effect (RMS-matched) | Dynamics / level effect | Verdict |
|---|---|---|---|
| `--exhaust-ir dry` | Max octave delta ~27–31 dB, crest +6–8 dB; removes the 23-mode procedural body/transfer and exposes sharp raw/noise spikes | AGC still normalizes peaks, but RMS drops ~5 dB for same peak; impulsive | **Major timbre culprit** |
| `--noise state` | Max octave delta ~21–35 dB; 8 kHz mean ~−28 dB (16 kHz ~−25 dB) relative to legacy: removes jitter and air-noise random modulation/mechanical texture | Crest slightly lower; hollow/dull/electronic | **Major timbre culprit** |
| `--source outlet-radiation` with procedural IR | Max octave delta ~5–10 dB; 1 kHz ~+5–9 dB, lower 63 Hz often ~−5–8 dB; derivative/outlet source shifts body balance | Crest +0.3–1.3 dB | **Moderate timbre change**; combined with dry stronger |
| `source outlet` + `dry` (four-way) | Max octave delta ~25–33 dB; dry dominates, outlet adds mid/high balance shift | Crest +8–12 dB | Combined nasal/harsh |
| `--mastering fixed` | RMS-matched octave deltas moderate at steady holds (mean/worst ~2–14 dB); no AGC peak flattening | RMS range ~−44..−16 dBFS, crest +4–9 dB (worst rapid-rev); idle near silence and 16-bit quantization floor | **Major dynamics/level culprit** |
| `--noise state --load-mix off` vs on | Nearly identical: load mix has negligible total-mix effect because base intake/mechanical layers are tiny under legacy levels | — | Not a significant culprit by itself |
| `--directivity` | Max octave delta <0.8 dB | Under legacy AGC the constant/load scaling is mostly normalized away | Benign alone; amplifies fixed-gain load spread |
| `--gate state` | All V8/boxer/inline steady/tuned holds 0.00 dB, crest 0.00 (shutdown max octave Δ 0.52 dB) | Preserves ignition-off run-down while spinning; fades/re-arms below 450 RPM | Benign with legacy AGC after gate fix |
| `--notches none` | Low-order content increases (crest −0.4..−1.3 dB) | — | Expected A/B control |
| `--audio-candidate-full` (old composite) | Mean octave delta ~30 dB, worst ~47 dB; warm idle 8 kHz ~−33 dB, 1–2 kHz ~+7–10 dB | RMS range −63.2..−27.7 dBFS, crest mean +9 dB, max +20 dB, limiter P95–P5 14.1 dB, rapid-rev tail −6.6 dB | Rejected as-is |

Together: dry IR + state flow noise remove the resonance body and random organic texture while pushing energy into the midrange (nasal/electronic), outlet-radiation shifts the source spectrum, and fixed 0.013 static gain vs legacy AGC creates a ~40 dB idle-to-limiter loudness swing with severe idle 16-bit quantization/crest breakdown. The A/B export then lowered legacy to candidate's quietest idle level, adding quantization grit to both.

## Conservative repaired candidate measurements

All 12 scenarios were re-rendered with `scripts/audio_regression.py` at 48 kHz, 4 threads, stereo 16-bit PCM (`captures/audio-regression/final-safe`, baseline `tests/audio_baseline_candidate_v1.json`) and compared against legacy (`captures/audio-regression/final-legacy`, baseline `tests/audio_baseline_v1.json`). Legacy re-renders are byte-identical to the committed baseline in every scenario (`bit_identical=True`, 0-sample frame errors, 0 clipped frames, repeats bit-identical). Candidate-safe has 0 clipped frames, repeats bit-identical and 0-sample frame errors.

| Scenario | Legacy RMS / peak dBFS | Candidate RMS / peak dBFS | Crest Δ dB | Max matched octave Δ dB | 80–250 Hz Δ dB | 1–4 kHz Δ dB | 4–10 kHz Δ dB | Max key-order Δ dB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| v8-start | -16.13 / -9.09 | -16.14 / -8.89 | +0.20 | 0.26 | -0.01 | +0.02 | +0.07 | 1.87 |
| v8-warm-idle | -15.17 / -9.09 | -15.17 / -8.89 | +0.19 | 0.23 | -0.09 | +0.42 | +0.04 | 1.63 |
| v8-cold-idle | -15.60 / -8.84 | -15.62 / -8.96 | -0.10 | 0.25 | +0.03 | -0.08 | +0.15 | 0.63 |
| v8-hold2500 | -17.32 / -8.97 | -17.33 / -8.89 | +0.09 | 0.58 | +0.06 | -0.31 | -0.32 | 0.95 |
| v8-hold4000 | -16.96 / -8.44 | -17.01 / -8.38 | +0.12 | 0.41 | -0.06 | -0.69 | -0.14 | 2.40 |
| v8-hold7800 | -17.50 / -7.88 | -17.47 / -8.13 | -0.28 | 1.45 | +0.04 | -1.18 | +0.04 | 2.27 |
| v8-limiter | -17.57 / -7.54 | -17.56 / -7.64 | -0.12 | 0.61 | -0.34 | +0.12 | -0.35 | 1.86 |
| v8-shutdown | -19.38 / -7.78 | -19.92 / -8.89 | -0.57 | 1.91 | +0.44 | -1.20 | -0.25 | 1.65 |
| v8-rapid-rev | -17.19 / -8.34 | -17.20 / -8.04 | +0.32 | 0.53 | +0.05 | +0.29 | +0.19 | 1.27 |
| v8-full-load | -17.05 / -8.29 | -17.04 / -8.27 | +0.02 | 0.53 | +0.09 | -0.51 | -0.45 | 1.04 |
| boxer6-hold4000 | -16.91 / -8.99 | -17.06 / -8.64 | +0.50 | 1.46 | +0.97 | +0.19 | +1.15 | 3.22 |
| inline4-hold4000 | -15.90 / -8.19 | -15.68 / -8.46 | -0.50 | 11.56 | +1.04 | +1.54 | +4.97 | 3.02 |

The only large candidate-safe deviation is inline-4 (octave 4 kHz +11.56 dB from centered single-bank source geometry; legacy-band 4–10 kHz +4.97 dB, within the initial ±5 dB target). V8 and boxer6 stay within 1.6 dB per octave. Shutdown is -0.54 dB RMS because the gate fades once below 450 RPM while legacy stays open until zero (run-down preserved while spinning, previously cut immediately). The 4–10 kHz inline-4 edge and all source-centering stereo effects need human listening.

Feature-isolation summary (all variants from `captures/audio-ab-isolation-final/isolation-report.json`; single features on top of legacy with `rateHardening=false`; 12 scenarios each):

| Variant | Max octave Δ (worst / mean) dB | Crest Δ mean / max dB | Un-matched RMS range dBFS | Limiter 10 ms RMS P95–P5 dB | Rapid-rev tail matched Δ dB |
|---|---:|---:|---:|---:|---:|
| legacy | 0 / 0 | 0 / 0 | -19.38..-15.17 | 3.13 | 0.00 |
| mastering-fixed | 13.74 / 6.19 | +5.54 / +9.04 | -43.64..-16.30 | 9.87 | -0.53 |
| gate-state | 0.52 / 0.04 | -0.05 / 0.00 | -19.91..-15.17 | 3.13 | +0.00 |
| propagation-path | 11.89 / 1.92 | +0.05 / +0.50 | -19.39..-15.17 | 2.54 | -0.03 |
| noise-state | 34.58 / 28.79 | -0.39 / -0.20 | -19.07..-14.89 | 3.33 | +0.03 |
| noise-state-nomix | 34.58 / 28.79 | -0.34 / -0.11 | -19.07..-14.89 | 3.33 | +0.03 |
| source-outlet-procedural | 9.55 / 7.44 | +0.55 / +1.25 | -20.01..-15.77 | 4.73 | +0.08 |
| dry-ir | 31.25 / 29.36 | +6.78 / +8.01 | -24.99..-20.48 | 3.82 | +0.45 |
| source-outlet-dry | 33.25 / 28.88 | +9.33 / +11.85 | -26.93..-21.81 | 11.38 | +0.44 |
| directivity | 0.66 / 0.32 | -0.05 / +0.23 | -19.38..-15.15 | 4.03 | -0.01 |
| notches-none | 2.61 / 0.53 | -0.52 / -0.07 | -19.36..-15.16 | 3.14 | +0.02 |
| rate-hardening | 0.03 / 0.02 | +0.00 / +0.03 | -19.38..-15.17 | 3.14 | -0.00 |
| combo-gate-path | 11.89 / 1.93 | -0.01 / +0.50 | -19.92..-15.17 | 2.54 | -0.03 |
| candidate-safe | 11.89 / 1.93 | -0.01 / +0.50 | -19.92..-15.17 | 2.54 | -0.03 |
| candidate-full | 47.32 / 30.04 | +9.15 / +19.73 | -63.21..-27.67 | 14.07 | -6.62 |

`combo-gate-path` and `candidate-safe` are bit-identical (same WAV hashes), confirming the preset only selects the state gate and path propagation. `rate-hardening` at 48 kHz changes octave bands by at most 0.03 dB, so it is spectrally benign while decoupled/opt-in. Mean matched octave deltas for dry-ir are +10.2/+17.5/+27.0/+29.4 dB at 2/4/8/16 kHz (harsh raw spikes), whereas state noise is -2.1/-9.1/-28.1/-25.5 dB at 2/4/8/16 kHz (hollow HF loss); outlet-radiation procedural adds +4.6 dB at 1 kHz and −4.9 dB at 63 Hz. The combination of dry-IR' sharp HF with state-noise's HF removal and midrange shift explains the nasal/thin full composite (1 kHz +5.2 dB, 2 kHz +10.9 dB, 8 kHz −29.7 dB).

### A/B listening files and acceptance checks

- 168 stereo pairs = 336 WAVs under `captures/audio-ab-isolation-final/listening/<variant>/<scenario>-A-legacy.wav` / `-B-<variant>.wav` (variants listed above; scenario names match the matrix). Un-matched full-dynamics 32-bit float stereo renders are in `captures/audio-ab-isolation-final/float/<variant>/<scenario>.wav`.
- Programmatic check of all 336 listening files: stereo 16-bit, **0 clipped samples**, max peak **-1.000 dBFS** (`mastering-fixed/v8-rapid-rev-B-mastering-fixed.wav`), max pair RMS mismatch **0.0000 dB**; all un-matched float paths exist. Level matching was done in 32-bit float before TPDF-dithered 16-bit quantization (never boosting a 16-bit render).
- Initial acceptance targets vs legacy for conservative candidate: 80–250 Hz max |Δ| **1.04 dB** (target ±3); 1–4 kHz **1.54 dB** (±3); 4–10 kHz **4.97 dB** (±5; inline-4), V8/boxer6 ≤1.15 dB; stable-RPM crest change max **0.50 dB** (tolerate ≤3 initially); limiter 10 ms RMS P95–P5 **2.54 dB** vs legacy 3.13 (target ≤6); rapid-rev tail after lift **-0.03 dB** vs legacy (target not below -6); deterministic repeats bit-identical. Matched listening-pair RMS is exact; un-matched steady RMS deltas are ≤0.15 dB except shutdown -0.54 dB.
- 48/96 alias residual: candidate-safe -34.51/-35.26/-35.11 dBFS (relative -20.66/-19.73/-18.71) for warm-idle/hold4000/limiter vs legacy -34.62/-35.65/-34.94 (-20.77/-20.22/-18.60): essentially unchanged because conservative preset intentionally leaves the legacy stochastic rate-dependent noise/filter chain untouched. Explicit `--rate-hardening` decouples the filter/mechanical normalization; the rejected full preset's improved residual (-98.56/-66.62/-53.53 dBFS in phase 1) required its state-noise grid plus hardening. 48 kHz remains the default.
- Performance (V8 dyno-hold 4000 RPM, 3.5 s, 4 threads, 48 kHz, host otherwise idle, sequential repeats): legacy median `audio_s=0.2051 s` (0.0586 s/sim s); conservative candidate median `audio_s=0.2043 s` (0.0584 s/sim s; procedural IR/AGC retained); full experimental preset `audio_s=0.1009 s` (0.0288 s/sim s; dry IR skips convolution). All within the ~0.10 s/sim-s budget.
- Zero-load V8 `start` trace (2.4 s, 4 threads): `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`, unchanged.

## Validation, parity and performance

- **Legacy default parity:** 12/12 scenario WAV hashes match committed `tests/audio_baseline_v1.json` bit-for-bit after all changes (e.g. v8-warm-idle `7270AC0E...37C1`), repeat renders bit-identical, 0 clipped frames, 0-sample frame errors. Zero-load V8 `start` trace unchanged: `3,963,205` bytes SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`.
- **Conservative candidate baseline:** `tests/audio_baseline_candidate_v1.json` generated by `python scripts/audio_regression.py --exe build/release/kinetra_cli.exe --output captures/audio-regression/final-safe --label candidate --audio-args="--audio-candidate" --threads 4 --write-baseline tests/audio_baseline_candidate_v1.json --alias`. Legacy verification run: `... --output captures/audio-regression/final-legacy --label legacy --audio-args="--audio-legacy" --threads 4 --baseline tests/audio_baseline_v1.json --alias`. Both report `issues=[]`.
- **Full experimental baseline:** `tests/audio_baseline_candidate_full_v1.json` retains the original phase-1 metrics; 11/12 scenario hashes match the old baseline exactly after the gate fix. Only v8-shutdown changed (new WAV hash `6A0ADE7A...02A7`, RMS -63.21 dBFS vs old -63.47) because ignition-off run-down now remains audible while spinning; the committed full baseline was updated for that scenario so `--audio-candidate-full` remains reproducible.
- **Validation additions (`tests/validation.cpp`, `audioRealismCandidates`):** option/preset field checks for conservative and full presets, legacy-mastering + state-gate audibility/level stability, full `{legacy,fixed,raw} × {legacy,state}` gate/mastering running+cranking matrix, legacy-mastering notch toggles, ignition-off run-down behavior, outlet-radiation explicit zero duct travel time, default legacy bit-identical output, and explicit independent rate hardening. Existing tests updated to enable `rateHardening` for 48/96 mechanical parity and the new run-down/fade expectation.
- **CPU tests:** `powershell -File scripts/build.ps1 -ToolchainRoot "C:\Users\Eric Tibratt\Documents\ChatGPT\Fluid Sim 3D\.tools" -Test`: **2/2 passed** (`validation` 161.58 s, `engine_operations` 7.31 s, total 168.90 s; only pre-existing validation line 781 narrowing warnings and `engine.cpp` C4324 warning).
- **CUDA tests:** `powershell -File scripts/build.ps1 -ToolchainRoot "C:\Users\Eric Tibratt\Documents\ChatGPT\Fluid Sim 3D\.tools" -Cuda -Test`: **4/4 passed** (`validation` 159.42 s, `engine_operations` 7.10 s, `cuda_parity` 0.25 s, `cuda_engine_conservation` 10.89 s, total 177.68 s).
- **A/B export integrity check:** all 336 stereo 16-bit pair WAVs read back as stereo; max peak -1.000 dBFS; max matched-pair RMS mismatch 0.0000 dB; 0 clipped samples; all 180 un-matched float renders (15 variants x 12 scenarios) exist.
- **Determinism:** all 12 candidate-safe and legacy runs repeat bit-identically; `candidate-safe` equals explicit `--gate state --propagation path` byte-for-byte (`F60D3EF6...07E2` for v8-warm-idle float).

## Remaining limitations and next steps

- The conservative preset intentionally keeps legacy mastering/AGC, source, procedural IR, flow noise and directivity because each experimental replacement either removed accepted timbre/texture (dry IR, state flow noise, outlet-radiation) or created large level/crest swings (fixed gain). State-scheduled peak-history-free level regulation, source/IR hybrid mixes (100/0, 90/10, 80/20, 70/30 with level/time alignment), gradual IR wet/dry reduction (100/85/70/50 % compensated) and retained organic modulation fractions are future controlled listening experiments, not enabled defaults.
- Experimental flags remain available for reproducibility/listening; the full composite stays rejected as a candidate default.
- Inline-4 path-resolved source centering changes stereo/phase vs legacy (ghost-bank removal is physically motivated) and has larger measured octave deltas than V8/boxer6; listen to its pair before adopting. Boxer6/V8/inline4 listening and future occupied-cabin/binaural/road-noise work remain out of scope per phase 1.
- The conservative preset leaves 48/96 alias behavior at legacy level; `--rate-hardening` (and state noise for full candidate) improve it but slightly alter 48 kHz top-octave filtering (18 kHz hardened output lowpass), so it is opt-in.
- External reference recordings remain unsynchronized and uncalibrated; no absolute SPL claim is made. The conservative pair was listened to by the user and approved as the application default; blind panel calibration remains open.

## Coordinator integration verification (2026-12-19)

- Merged Agent 14 (`cb4cbce`) into `master`; legacy remained byte-identical at that checkpoint.
- CPU `scripts/build.ps1 -Test`: **2/2 passed** (`validation` 159.66 s, `engine_operations` 6.94 s).
- CUDA `scripts/build.ps1 -Cuda -Test -Install`: **4/4 passed** (`validation` 160.28 s, `engine_operations` 6.85 s, `cuda_parity` 0.25 s, `cuda_engine_conservation` 10.95 s); installed combined `out/` release binaries.
- V8 zero-load `start` trace (2.4 s, 4 threads): `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` ? unchanged.
- Four-camera desktop smoke (`out/kinetra_drive.exe`, 5 s, 10 threads): chase/front/orbit/engine all `exit=0 ok=True`, `59.99-60.01 FPS`, physics `0.99976-1.00000x`, `0` underrun blocks, no error.
- Installed CLI conservative candidate sanity (`--engine v8 --scenario warm-idle --seconds 1 --threads 4 --audio --audio-candidate --audio-diagnostics --wav-f32 --wav`): `48000` frames, 0 clipped, `mastering=legacy gate_mode=state propagation=path noise=legacy source=runner exhaust_ir=procedural rate_hardening=0`, float WAV `format_tag=3`, 2 channels, 48 kHz, 32-bit.
- Corrected stereo listening pairs copied to ignored `captures/audio-safe/` and published at `https://raw.githack.com/erictibratt/kinetra-dynamics/audio-ab-preview/preview/audio-safe/index.html` (separate preview branch, not merged into `master`). The user listened to the repaired stereo pairs, judged them close to legacy and preferred the conservative preset; it is now the application default (`audioDefaultOptions()`), with legacy restored by `--audio-legacy`.

## Default switch after user listening approval (2026-12-19)

- User listened to the corrected stereo `captures/audio-safe/` pairs and reported that the conservative preset sounded better/close to legacy; requested it as the standard.
- `include/kinetra/audio.hpp`/`src/audio.cpp` add `audioDefaultOptions()` returning `audioCandidateOptions()`. `src/cli.cpp`, `src/drive_desktop.cpp` and `src/desktop_runtime.cpp` now use it as the application default; `--audio-legacy` restores the original legacy chain, while `--audio-candidate` remains accepted as the conservative preset and `--audio-candidate-full` keeps the rejected composite (including `--rate-hardening`). Individual flags still override.
- Low-level `AudioOptions{}` defaults remain legacy so existing library/baseline tests reproduce legacy bit-for-bit; validation adds a check that `audioDefaultOptions()` matches the conservative preset fields.
- CPU `scripts/build.ps1 -Test`: **2/2 passed** (`validation` 159.87 s, `engine_operations` 6.84 s).
- CUDA `scripts/build.ps1 -Cuda -Test -Install`: **4/4 passed** (`validation` 158.07 s, `engine_operations` 7.83 s, `cuda_parity` 0.25 s, `cuda_engine_conservation` 8.89 s); installed combined `out/` release binaries.
- Installed default CLI diagnostics (`--engine v8 --scenario warm-idle --seconds 1 --threads 4 --audio --audio-diagnostics`): `mastering=legacy gate_mode=state propagation=path noise=legacy source=runner exhaust_ir=procedural notches=hf directivity=0 rate_hardening=0 load_mix=0`; `--audio-legacy` reports `gate_mode=legacy propagation=legacy` and legacy travel times `0.004604/0.005054 s`.
- Desktop default log now reports `audio_mastering=legacy`, `audio_source=runner`, `audio_gate=state`, `audio_propagation=path`, `audio_noise=legacy`, `audio_exhaust_ir=procedural`, `audio_directivity=0`, no error.
- V8 zero-load `start` trace remains `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`.
- New-default analysis render folder (ignored): `captures/audio-new-default/default/<scenario>.wav` (new default, 12 scenarios, stereo 48 kHz 16-bit) and `captures/audio-new-default/legacy/<scenario>.wav` (legacy for comparison), plus `README.md` with per-file SHA-256; zip `captures/Kinetra-ljud-ny-standard.zip` uploaded at `https://files.catbox.moe/w3non6.zip`.
- `scripts/audio_isolation.py` updated so `legacy` and all single-feature isolation variants explicitly pass `--audio-legacy` before their single override; `candidate-safe` selects `--audio-candidate`. Corrected-command docs in `AUDIO_REALISM_PHASE1.md` use `--audio-args="--audio-legacy"` for legacy baseline reproduction.
