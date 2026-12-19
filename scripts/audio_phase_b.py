#!/usr/bin/env python3
"""Phase B gentle engine/exhaust audio improvement candidate preparation.

Renders the current default chain and the four opt-in Phase B gentle listening
candidates (`--audio-candidate-resonance-gentle`,
`--audio-candidate-attack-gentle`, `--audio-candidate-dynamics-gentle`,
`--audio-candidate-spectral`) for the same 14 scenarios as Phase A, exports
float-domain RMS-matched stereo 16-bit TPDF listening pairs and common-gain
un-matched pairs, verifies the current default against
`tests/audio_baseline_candidate_v1.json`, and reports objective metrics and
diagnostics including limiter envelope modulation/recovery, resonance sweep
comparison, combo overlap, and a 48/96 kHz warm-idle check.

Only the Python standard library is used. Outputs stay in ignored captures/.
"""

import argparse
import array
import concurrent.futures
import csv
import json
import math
import pathlib
import subprocess
import sys
import wave

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import fft
from audio_isolation import (analyze, band_levels, parse_diagnostics, read_float_wav,
                             rms_10ms_p95_minus_p5_db, write_dithered_stereo)
from audio_phase_a import (LEGACY_BANDS, OCTAVE_KEYS, SCENARIOS, WINDOWS,
                           analyze_render, compare_to_default, narrow_band_dbfs,
                           pcm16_wav_sha256, render_command, sha256_file)
from audio_regression import windowed_band_levels

VARIANTS = {
    "default": [],
    "resonance-gentle": ["--audio-candidate-resonance-gentle"],
    "attack-gentle": ["--audio-candidate-attack-gentle"],
    "dynamics-gentle": ["--audio-candidate-dynamics-gentle"],
    "spectral": ["--audio-candidate-spectral"],
}
CANDIDATES = ["resonance-gentle", "attack-gentle", "dynamics-gentle", "spectral"]
PHASE_A_DYNAMICS_FLAGS = ["--audio-candidate-dynamics"]


def db_amp(value):
    return 20.0 * math.log10(max(1e-12, abs(value)))


def db_power(value):
    return 10.0 * math.log10(max(1e-24, value))


# ---------------------------------------------------------------------------
# True-peak estimate and limiter-envelope diagnostics
# ---------------------------------------------------------------------------

def _sinc(x):
    if abs(x) < 1e-12:
        return 1.0
    return math.sin(math.pi * x) / (math.pi * x)


def _build_true_peak_phases(taps=8):
    phases = []
    for frac in (-0.75, -0.5, -0.25, 0.25, 0.5, 0.75):
        coefficients = []
        for k in range(-taps + 1, taps + 1):
            t = frac - k
            if abs(t) >= taps:
                continue
            window = 0.5 + 0.5 * math.cos(math.pi * t / taps)
            coefficients.append((k, _sinc(t) * window))
        phases.append(coefficients)
    return phases


TRUE_PEAK_PHASES = _build_true_peak_phases()


def true_peak_sample(left, right):
    """4x windowed-sinc intersample peak estimate around significant maxima.

    Sample peak is always included. Inter-sample values are evaluated at
    +-0.25/0.5/0.75 sample offsets around local maxima whose magnitude is at
    least 70% of the channel sample peak; this is a deterministic documented
    estimate rather than a full oversampled true-peak meter.
    """
    best = 0.0
    for channel in (left, right):
        peak = max((abs(v) for v in channel), default=0.0)
        if peak <= 0.0:
            continue
        best = max(best, peak)
        threshold = peak * 0.7
        n = len(channel)
        for i in range(2, n - 2):
            magnitude = abs(channel[i])
            if magnitude < threshold:
                continue
            if magnitude < abs(channel[i - 1]) or magnitude < abs(channel[i + 1]):
                continue
            for phase in TRUE_PEAK_PHASES:
                value = 0.0
                for k, weight in phase:
                    index = i + k
                    if 0 <= index < n:
                        value += channel[index] * weight
                if abs(value) > best:
                    best = abs(value)
    return best


def true_peak_dbfs(left, right):
    return db_amp(true_peak_sample(left, right))


def limiter_envelope_modulation(mono, rate, begin=1.5):
    """10 ms RMS envelope modulation near the ~8.4 Hz limiter cycle and harmonics."""
    block = max(1, round(rate * 0.01))
    first = max(0, round(begin * rate))
    levels = []
    for start in range(first, len(mono) - block + 1, block):
        chunk = mono[start:start + block]
        levels.append(10.0 * math.log10(max(1e-24, sum(v * v for v in chunk) / len(chunk))))
    if len(levels) < 8:
        return {"frames": len(levels)}
    mean_level = sum(levels) / len(levels)
    centered = [value - mean_level for value in levels]
    std_db = math.sqrt(sum(v * v for v in centered) / len(centered))
    nfft = 1
    while nfft * 2 <= len(centered):
        nfft *= 2
    nfft = max(1024, nfft)
    window = [0.5 - 0.5 * math.cos(2.0 * math.pi * i / (len(centered) - 1))
              for i in range(len(centered))]
    window_sum = sum(window)
    padded = [centered[i] * window[i] for i in range(len(centered))] + \
             [0.0] * (nfft - len(centered))
    spectrum = fft(padded)
    env_rate = 100.0
    bins = []
    for k in range(1, nfft // 2):
        frequency = k * env_rate / nfft
        if frequency > 60.0:
            break
        power = spectrum[k].real ** 2 + spectrum[k].imag ** 2
        bins.append((k, frequency, power))

    def amplitude_db_near(target, tolerance=0.75):
        power = sum(p for _, frequency, p in bins if abs(frequency - target) <= tolerance)
        # Two-sided Hann-windowed sinusoid energy -> amplitude in envelope dB.
        amplitude = 2.0 * math.sqrt(2.0 * power) / max(1e-30, window_sum)
        return db_amp(amplitude)

    peak_frequency, peak_power = (0.0, 0.0)
    for _, frequency, power in bins:
        if power > peak_power:
            peak_power = power
            peak_frequency = frequency
    peak_amplitude = 2.0 * math.sqrt(2.0 * peak_power) / max(1e-30, window_sum)
    harmonics = {}
    for label, frequency in (("8p4_hz", 8.45), ("16p8_hz", 16.90),
                             ("25p2_hz", 25.35), ("33p6_hz", 33.80),
                             ("42p0_hz", 42.25)):
        harmonics[label] = amplitude_db_near(frequency)
    return {
        "begin_s": begin,
        "frames": len(levels),
        "mean_envelope_dbfs": mean_level,
        "envelope_std_db": std_db,
        "peak_modulation_frequency_hz": peak_frequency,
        "peak_modulation_amplitude_db": db_amp(peak_amplitude),
        "modulation_amplitude_db": harmonics,
        "p95_p5_db": rms_10ms_p95_minus_p5_db(mono, rate, begin),
    }


def read_trace_limiter_transitions(path):
    transitions = []
    prior = None
    with open(path, newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle):
            flag = int(float(row["limiter"]))
            if prior is not None and flag != prior:
                transitions.append({"time_s": float(row["time_s"]), "value": flag})
            prior = flag
    return transitions


def block_rms(mono, rate, block_seconds=0.01):
    block = max(1, round(rate * block_seconds))
    values = []
    for start in range(0, len(mono) - block + 1, block):
        chunk = mono[start:start + block]
        values.append(math.sqrt(sum(v * v for v in chunk) / len(chunk)))
    return values


def limiter_gain_ratio_metrics(default_stem, candidate_stem, reference_stem, rate, transitions):
    """Recover applied-gain ratio and effective AGC weight from post-mastering stems.

    The exhaust source/spatial path are identical across default, the dynamics
    variants and the weight-0 reference (`--agc-correction 0`, applied gain =
    agcBaseGain = 0.013). With block RMS values:
        ref = E * base,  default = E * agc,  candidate = E * appliedGain
    so candidate/default is the applied-gain ratio and effective weight is
        w = log(candidate / ref) / log(default / ref).
    Entry time is measured to 63%/90% of the settled post-engagement weight
    shift; exit behavior is measured across limiter-off intervals (the
    v8-limiter scenario ends with the limiter still cycling, so a full exit
    settle is not observable within 5 s)."""
    default_blocks = block_rms(default_stem, rate)
    candidate_blocks = block_rms(candidate_stem, rate)
    reference_blocks = block_rms(reference_stem, rate)
    ratio = []
    weights = []
    for d, c, r in zip(default_blocks, candidate_blocks, reference_blocks):
        if d > 1e-8 and c > 0.0:
            ratio.append(20.0 * math.log10(c / d))
        else:
            ratio.append(None)
        if d > 1e-8 and c > 0.0 and r > 1e-8:
            numerator = math.log(c / r)
            denominator = math.log(d / r)
            # Effective weight is ill-conditioned when the default AGC gain is
            # within ~5% of the fixed base gain (log ratio near zero).
            weights.append(numerator / denominator if abs(denominator) > 0.05 else None)
        else:
            weights.append(None)
    valid = [(i, value) for i, value in enumerate(ratio) if value is not None]
    valid_w = [(i, value) for i, value in enumerate(weights) if value is not None]
    if not valid or not valid_w:
        return {"error": "no usable stem blocks"}
    start_times = [t["time_s"] for t in transitions if t["value"] == 1]
    entry_time = start_times[0] if start_times else None
    if entry_time is None:
        return {"entry_time_s": None, "note": "limiter never engages"}
    pre = [value for i, value in valid_w if 0.8 <= i * 0.01 <= max(0.85, entry_time - 0.05)]
    post_plateau = [value for i, value in valid_w
                    if max(entry_time + 0.5, 4.0) <= i * 0.01 <= 5.0]
    pre_ratio = [value for i, value in valid if 0.8 <= i * 0.01 <= max(0.85, entry_time - 0.05)]
    post_ratio = [value for i, value in valid
                  if max(entry_time + 0.5, 4.0) <= i * 0.01 <= 5.0]
    if not pre or not post_plateau or not pre_ratio or not post_ratio:
        return {"entry_time_s": entry_time, "error": "missing pre/post window"}
    pre_mean = sum(pre) / len(pre)
    plateau_mean = sum(post_plateau) / len(post_plateau)
    delta = plateau_mean - pre_mean
    entry_63 = entry_90 = None
    if abs(delta) > 1e-4:
        for i, value in valid_w:
            if i * 0.01 < entry_time:
                continue
            fraction = (value - pre_mean) / delta
            if entry_63 is None and fraction >= 0.63:
                entry_63 = i * 0.01 - entry_time
            if entry_90 is None and fraction >= 0.90:
                entry_90 = i * 0.01 - entry_time
            if entry_90 is not None:
                break
    off_swings = []
    off_weight_swings = []
    on_weight_swings = []
    for first, second in zip(transitions, transitions[1:]):
        begin_i = int(round(first["time_s"] * 100))
        end_i = int(round(second["time_s"] * 100)) - 1
        if not (0 <= begin_i < end_i < len(weights)):
            continue
        if first["value"] == 1 and second["value"] == 0:
            if ratio[begin_i] is not None and ratio[end_i] is not None:
                off_swings.append(ratio[end_i] - ratio[begin_i])
            if weights[begin_i] is not None and weights[end_i] is not None:
                off_weight_swings.append(weights[end_i] - weights[begin_i])
        elif first["value"] == 0 and second["value"] == 1:
            if weights[begin_i] is not None and weights[end_i] is not None:
                on_weight_swings.append(weights[end_i] - weights[begin_i])
    values = [value for _, value in valid]
    weight_values = [value for _, value in valid_w]
    return {
        "effective_weight_valid_blocks": len(valid_w),
        "total_blocks": len(ratio),
        "entry_time_s": entry_time,
        "pre_limiter_mean_gain_ratio_db": sum(pre_ratio) / len(pre_ratio),
        "post_engagement_mean_gain_ratio_db": sum(post_ratio) / len(post_ratio),
        "engaged_gain_ratio_shift_db": (sum(post_ratio) / len(post_ratio)
                                        - sum(pre_ratio) / len(pre_ratio)),
        "pre_limiter_mean_effective_weight": pre_mean,
        "post_engagement_mean_effective_weight": plateau_mean,
        "engaged_effective_weight_shift": delta,
        "entry_time_to_63pct_s": entry_63,
        "entry_time_to_90pct_s": entry_90,
        "gain_ratio_min_db": min(values),
        "gain_ratio_max_db": max(values),
        "gain_ratio_std_db": math.sqrt(sum((v - sum(values) / len(values)) ** 2 for v in values) / len(values)),
        "effective_weight_min": min(weight_values),
        "effective_weight_max": max(weight_values),
        "limiter_off_interval_mean_gain_swing_db": (sum(off_swings) / len(off_swings) if off_swings else None),
        "limiter_off_interval_mean_weight_swing": (sum(off_weight_swings) / len(off_weight_swings)
                                                   if off_weight_swings else None),
        "limiter_on_interval_mean_weight_swing": (sum(on_weight_swings) / len(on_weight_swings)
                                                  if on_weight_swings else None),
        "limiter_active_at_end": bool(transitions and transitions[-1]["value"] == 1),
        "note": ("v8-limiter ends with the limiter still engaged; off-interval swings are the "
                 "observable partial exit recovery between cycles"),
    }


# ---------------------------------------------------------------------------
# Renders and analyses
# ---------------------------------------------------------------------------

def run_render(exe, scenario, wav, trace, threads, flags, extra=None):
    command = render_command(exe, scenario, wav, trace, threads, flags)
    if extra:
        command = command[:-len(flags)] + extra + command[-len(flags):] if flags else command + extra
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    return command, parse_diagnostics(result.stdout)


def render_float_variant(exe, output, scenario, variant, flags, threads, args, metadata, cached):
    float_dir = output / "float"
    trace_dir = output / "traces"
    wav = float_dir / variant / f"{scenario}.wav"
    trace = trace_dir / f"{scenario}.csv" if variant == "default" else None
    if args.reuse and wav.exists() and (trace is None or trace.exists()):
        metadata.setdefault(variant, {})[scenario] = cached.get(variant, {}).get(scenario, {})
        return None
    wav.parent.mkdir(parents=True, exist_ok=True)
    trace_dir.mkdir(parents=True, exist_ok=True)
    command, diagnostics = run_render(exe, scenario, wav, trace, threads, flags)
    metadata.setdefault(variant, {})[scenario] = {
        **diagnostics,
        "command": " ".join(command),
        "wav_sha256": sha256_file(wav),
    }
    return variant, scenario, diagnostics


def analyze_variant(rate, left, right, scenario, trace_path):
    report = analyze_render(rate, left, right, scenario, trace_path)
    report["true_peak_dbfs"] = true_peak_dbfs(left, right)
    mono = [(a + b) * 0.5 for a, b in zip(left, right)]
    if scenario == "v8-limiter":
        report["limiter_envelope_modulation"] = limiter_envelope_modulation(mono, rate, 1.5)
    return report


def read_pcm16_wav(path):
    with wave.open(str(path), "rb") as handle:
        channels = handle.getnchannels()
        width = handle.getsampwidth()
        rate = handle.getframerate()
        frames = handle.getnframes()
        compression = handle.getcomptype()
        raw = handle.readframes(frames)
    samples = array.array("h")
    samples.frombytes(raw)
    if sys.byteorder != "little":
        samples.byteswap()
    left = samples[0::channels]
    right = samples[1::channels] if channels > 1 else left
    peak = max(max((abs(v) for v in left), default=0), max((abs(v) for v in right), default=0))
    squares = sum(v * v for v in left) + sum(v * v for v in right)
    clipped = sum(1 for v in left if abs(v) >= 32767) + sum(1 for v in right if abs(v) >= 32767)
    stereo_rms = math.sqrt(squares / max(1, 2 * len(left))) / 32768.0
    return {
        "channels": channels, "sample_width": width, "rate": rate, "frames": frames,
        "compression": compression, "peak_dbfs": db_amp(peak / 32768.0),
        "rms_dbfs": db_amp(stereo_rms), "stereo_rms": stereo_rms, "clipped": clipped,
    }


def summarize_sweep(report):
    transfer = report.get("transfer", {})
    peak = transfer.get("peak_200_900_hz") or {}
    mean_300 = transfer.get("mean_gain_280_360_hz_db")
    mean_700 = transfer.get("mean_gain_560_760_hz_db")
    neighbor_mean = ((mean_300 + mean_700) * 0.5
                     if mean_300 is not None and mean_700 is not None else None)
    peak_db = peak.get("gain_db")
    dominance = (peak_db - neighbor_mean
                 if peak_db is not None and neighbor_mean is not None else None)
    dominance_vs_max = (peak_db - max(mean_300, mean_700)
                        if peak_db is not None and mean_300 is not None and mean_700 is not None else None)
    by_rpm = report.get("by_rpm_bin", {})
    shares = {}
    for key in ("3000-4000", "4000-5000", "6000-7000"):
        if key in by_rpm:
            shares[key] = {
                "mean_band_420_440_fraction": by_rpm[key].get("mean_band_420_440_fraction"),
                "max_band_420_440_fraction": by_rpm[key].get("max_band_420_440_fraction"),
                "windows": by_rpm[key].get("windows"),
            }
    return {
        "peak_200_900_hz": {"hz": peak.get("hz"), "gain_db": peak_db},
        "mean_gain_280_360_hz_db": mean_300,
        "mean_gain_560_760_hz_db": mean_700,
        "peak_to_neighbor_mean_dominance_db": dominance,
        "peak_to_neighbor_max_dominance_db": dominance_vs_max,
        "band_420_440_fraction_by_rpm": shares,
        "all_by_rpm_bin": by_rpm,
    }


def run_sweep(exe, directory, threads, reuse, audio_args, label):
    report_path = directory / "sweep" / "sweep-report.json"
    if reuse and report_path.exists():
        report = json.loads(report_path.read_text(encoding="utf-8"))
    else:
        script = pathlib.Path(__file__).resolve().parent / "audio_fidelity_diagnostics.py"
        command = [sys.executable, str(script), "--exe", str(exe), "--output", str(directory),
                   "--mode", "sweep", "--threads", str(threads),
                   f"--audio-args={audio_args}"]
        if reuse:
            command.append("--reuse")
        print(f"running resonance sweep ({label})", flush=True)
        subprocess.run(command, check=True)
        report = json.loads(report_path.read_text(encoding="utf-8"))
    return summarize_sweep(report)


def sample_rate_check(exe, output, threads, args):
    directory = output / "sample-rate-check"
    directory.mkdir(parents=True, exist_ok=True)
    variants = {"default": [], **VARIANTS}
    variants.pop("default", None)
    all_variants = {"default": [], **VARIANTS}
    tasks = []
    for variant, flags in all_variants.items():
        wav = directory / f"{variant}-96000.wav"
        if args.reuse and wav.exists():
            continue
        command = [str(exe)] + SCENARIOS["v8-warm-idle"] + [
            "--threads", str(threads), "--rate", "96000", "--wav", str(wav),
            "--wav-f32", "--audio-diagnostics",
        ] + flags
        tasks.append((variant, command))
    if tasks:
        print(f"rendering {len(tasks)} 96 kHz warm-idle checks", flush=True)
        def run_task(task):
            variant, command = task
            result = subprocess.run(command, check=True, capture_output=True, text=True)
            return variant, parse_diagnostics(result.stdout)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for variant, diagnostics in pool.map(run_task, tasks):
                (directory / f"{variant}-96000.json").write_text(
                    json.dumps(diagnostics, indent=2) + "\n", encoding="utf-8")
                print(f"rendered 96k {variant}", flush=True)
    report = {}
    for variant, flags in all_variants.items():
        wav48 = output / "float" / variant / "v8-warm-idle.wav"
        wav96 = directory / f"{variant}-96000.wav"
        if not wav48.exists() or not wav96.exists():
            continue
        rate48, l48, r48 = read_float_wav(wav48)
        rate96, l96, r96 = read_float_wav(wav96)
        m48 = analyze(rate48, l48, r48)
        m96 = analyze(rate96, l96, r96)
        oct48 = band_levels([(a + b) * 0.5 for a, b in zip(l48, r48)], rate48)
        oct96 = band_levels([(a + b) * 0.5 for a, b in zip(l96, r96)], rate96)
        mono_delta = m96["mono_rms_dbfs"] - m48["mono_rms_dbfs"]
        octave_delta = {
            key: oct96[key] - oct48[key] - mono_delta
            for key in ("125_hz", "500_hz", "1000_hz", "2000_hz", "4000_hz", "8000_hz")
        }
        report[variant] = {
            "rms48": m48["stereo_rms_dbfs"], "rms96": m96["stereo_rms_dbfs"],
            "mono_rms48": m48["mono_rms_dbfs"], "mono_rms96": m96["mono_rms_dbfs"],
            "peak48": m48["peak_dbfs"], "peak96": m96["peak_dbfs"],
            "true_peak48_dbfs": true_peak_dbfs(l48, r48),
            "true_peak96_dbfs": true_peak_dbfs(l96, r96),
            "matched_octave_delta_96_48_db": {k: round(v, 3) for k, v in octave_delta.items()},
            "octave_bands48_dbfs": oct48, "octave_bands96_dbfs": oct96,
            "clipped48": m48["clipped_samples_float"], "clipped96": m96["clipped_samples_float"],
            "finite48": all(math.isfinite(a) and math.isfinite(b) for a, b in zip(l48, r48)),
            "finite96": all(math.isfinite(a) and math.isfinite(b) for a, b in zip(l96, r96)),
        }
    (directory / "sample-rate-check.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def phase_a_reference_summary(path):
    if not path.exists():
        return None
    data = json.loads(path.read_text(encoding="utf-8"))
    summary = {}
    for candidate in ("resonance", "attack", "dynamics"):
        entries = []
        for scenario, result in data.get("results", {}).items():
            item = result.get("candidates", {}).get(candidate)
            if item:
                entries.append((scenario, item))
        if not entries:
            continue
        whole_1k4k = [item["comparison"]["band_1000_4000_matched_delta_db"] for _, item in entries]
        whole_4k10k = [item["comparison"]["band_4000_10000_matched_delta_db"] for _, item in entries]
        band_430 = [item["comparison"]["band_420_445_matched_delta_db"] for _, item in entries]
        octave_2k = [item["comparison"]["rms_matched_octave_delta_db"]["2000_hz"] for _, item in entries]
        crest = [item["comparison"]["crest_delta_db"] for _, item in entries]
        max_oct = [item["comparison"]["max_abs_rms_matched_octave_delta_db"] for _, item in entries]
        max_order = []
        steady_1k4k = []
        steady_4k10k = []
        steady_2k = []
        limiter = []
        for _, item in entries:
            orders = item["comparison"].get("matched_order_delta_db") or {}
            if orders:
                max_order.append(max(abs(v) for v in orders.values()))
            steady_window = next((key for key in ("last_second", "gas_on", "pre_cut")
                                  if key in item["comparison"].get("window_band_matched_delta_db", {})), None)
            if steady_window:
                bands = item["comparison"]["window_band_matched_delta_db"][steady_window]
                steady_1k4k.append(bands.get("1000-4000_hz"))
                steady_4k10k.append(bands.get("4000-10000_hz"))
                octs = item["comparison"].get("window_octave_matched_delta_db", {}).get(steady_window, {})
                if "2000_hz" in octs:
                    steady_2k.append(octs["2000_hz"])
            if "limiter_10ms_rms_p95_p5_settled_db" in item["metrics"]:
                limiter.append(item["metrics"]["limiter_10ms_rms_p95_p5_settled_db"])
        summary[candidate] = {
            "whole_1k4k_matched_db_range": [min(whole_1k4k), max(whole_1k4k)],
            "whole_4k10k_matched_db_range": [min(whole_4k10k), max(whole_4k10k)],
            "band_420_445_matched_db_range": [min(band_430), max(band_430)],
            "octave_2000_matched_db_range": [min(octave_2k), max(octave_2k)],
            "crest_delta_db_range": [min(crest), max(crest)],
            "max_octave_matched_db_range": [min(max_oct), max(max_oct)],
            "max_order_matched_db_range": [min(max_order), max(max_order)] if max_order else None,
            "steady_1k4k_matched_db_range": [min(v for v in steady_1k4k if v is not None),
                                             max(v for v in steady_1k4k if v is not None)]
                                            if steady_1k4k else None,
            "steady_4k10k_matched_db_range": [min(v for v in steady_4k10k if v is not None),
                                              max(v for v in steady_4k10k if v is not None)]
                                             if steady_4k10k else None,
            "steady_2000_octave_matched_db_range": [min(steady_2k), max(steady_2k)] if steady_2k else None,
            "limiter_p95_p5_db": limiter[0] if limiter else None,
        }
    if "derived" in data:
        summary["derived"] = data["derived"]
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=pathlib.Path)
    parser.add_argument("--output", default=pathlib.Path("captures/audio-phase-b"),
                        type=pathlib.Path)
    parser.add_argument("--baseline", default=pathlib.Path("tests/audio_baseline_candidate_v1.json"),
                        type=pathlib.Path)
    parser.add_argument("--phase-a-report",
                        default=pathlib.Path("captures/audio-astra-prep/phase-a-report.json"),
                        type=pathlib.Path)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--scenario", action="append")
    parser.add_argument("--reuse", action="store_true")
    parser.add_argument("--skip-unmatched", action="store_true")
    parser.add_argument("--skip-sweep", action="store_true")
    args = parser.parse_args()
    exe = args.exe.resolve()
    scenarios = args.scenario or list(SCENARIOS)
    output = args.output
    float_dir = output / "float"
    trace_dir = output / "traces"
    for variant in VARIANTS:
        (float_dir / variant).mkdir(parents=True, exist_ok=True)
    trace_dir.mkdir(parents=True, exist_ok=True)
    output.mkdir(parents=True, exist_ok=True)

    # Render all float variants.
    metadata_path = output / "metadata.json"
    cached = json.loads(metadata_path.read_text(encoding="utf-8")) if metadata_path.exists() else {}
    metadata = {}
    tasks = []
    for scenario in scenarios:
        for variant, flags in VARIANTS.items():
            wav = float_dir / variant / f"{scenario}.wav"
            trace = trace_dir / f"{scenario}.csv" if variant == "default" else None
            if args.reuse and wav.exists() and (trace is None or trace.exists()):
                metadata.setdefault(variant, {})[scenario] = cached.get(variant, {}).get(scenario, {})
                continue
            tasks.append((variant, scenario, flags))
    if tasks:
        print(f"rendering {len(tasks)} float runs with {args.jobs} jobs", flush=True)
        def run_task(task):
            variant, scenario, flags = task
            wav = float_dir / variant / f"{scenario}.wav"
            trace = trace_dir / f"{scenario}.csv" if variant == "default" else None
            command, diagnostics = run_render(exe, scenario, wav, trace, args.threads, flags)
            metadata.setdefault(variant, {})[scenario] = {
                **diagnostics,
                "command": " ".join(command),
                "wav_sha256": sha256_file(wav),
            }
            return variant, scenario, diagnostics
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for variant, scenario, diagnostics in pool.map(run_task, tasks):
                print(f"rendered {variant:16s} {scenario:20s} "
                      f"audio_s={diagnostics.get('audio_s')}", flush=True)
        metadata_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    else:
        print("reusing existing float renders", flush=True)

    # Baseline default identity verification (12 classical matrix scenarios).
    baseline = json.loads(args.baseline.read_text(encoding="utf-8")) if args.baseline.exists() else None
    baseline_check = {}
    issues = []
    if baseline:
        for scenario, entry in baseline.get("scenarios", {}).items():
            wav_path = float_dir / "default" / f"{scenario}.wav"
            if not wav_path.exists():
                continue
            digest, frames = pcm16_wav_sha256(wav_path)
            expected_hash = entry.get("wav_sha256")
            expected_frames = entry.get("frames")
            match = digest == expected_hash and frames == expected_frames
            baseline_check[scenario] = {
                "pcm16_sha256": digest, "expected_sha256": expected_hash,
                "frames": frames, "expected_frames": expected_frames,
                "bit_identical": match,
            }
            if not match:
                issues.append(f"default baseline mismatch for {scenario}")

    # Analyze every render (store metrics only; reload floats for pair export).
    analysis = {}
    limiter_modulation = {}
    for scenario in scenarios:
        analysis[scenario] = {}
        for variant in VARIANTS:
            wav = float_dir / variant / f"{scenario}.wav"
            if not wav.exists():
                continue
            rate, left, right = read_float_wav(wav)
            trace = trace_dir / f"{scenario}.csv"
            entry = analyze_variant(rate, left, right, scenario, trace)
            entry["wav_sha256"] = sha256_file(wav)
            entry["diagnostics"] = metadata.get(variant, {}).get(scenario, {})
            analysis[scenario][variant] = entry
            if scenario == "v8-limiter" and "limiter_envelope_modulation" in entry:
                limiter_modulation[variant] = entry["limiter_envelope_modulation"]
            if not entry["finite"]:
                issues.append(f"non-finite samples in {variant}/{scenario}")
            if entry["clipped_samples_float"] != 0:
                issues.append(f"clipped float samples in {variant}/{scenario}")
            if entry["peak_dbfs"] >= -0.02:
                issues.append(f"peak too close to full scale in {variant}/{scenario}")

    # Listening and common-gain un-matched exports.
    global_peak = 0.0
    for scenario in scenarios:
        for variant in VARIANTS:
            if variant in analysis.get(scenario, {}):
                global_peak = max(global_peak, analysis[scenario][variant]["peak"])
    global_gain = (10.0 ** (-1.0 / 20.0)) / global_peak if global_peak > 0 else 0.0
    global_gain_db = db_amp(global_gain)
    pair_report = {}
    for scenario in scenarios:
        if "default" not in analysis.get(scenario, {}):
            continue
        standard = analysis[scenario]["default"]
        rate, default_left, default_right = read_float_wav(float_dir / "default" / f"{scenario}.wav")
        for candidate in CANDIDATES:
            if candidate not in analysis[scenario]:
                continue
            variant = analysis[scenario][candidate]
            cand_rate, cand_left, cand_right = read_float_wav(float_dir / candidate / f"{scenario}.wav")
            target = min(
                standard["stereo_rms"],
                standard["stereo_rms"] * 10.0 ** (-1.0 / 20.0) / max(1e-30, standard["peak"]),
                variant["stereo_rms"] * 10.0 ** (-1.0 / 20.0) / max(1e-30, variant["peak"]),
            ) if standard["peak"] > 0 and variant["peak"] > 0 else 0.0
            gain_default = target / max(1e-30, standard["stereo_rms"])
            gain_variant = target / max(1e-30, variant["stereo_rms"])
            pair_dir = output / "listening" / candidate
            a_path = pair_dir / f"{scenario}-A-default.wav"
            b_path = pair_dir / f"{scenario}-B-{candidate}.wav"
            write_dithered_stereo(a_path, rate, default_left, default_right, gain_default)
            write_dithered_stereo(b_path, cand_rate, cand_left, cand_right, gain_variant)
            entry = {
                "a": str(a_path), "b": str(b_path),
                "pair_rms_dbfs": db_amp(target),
                "gain_a_db": db_amp(gain_default),
                "gain_b_db": db_amp(gain_variant),
            }
            if not args.skip_unmatched:
                unmatched_dir = output / "unmatched16" / candidate
                ua = unmatched_dir / f"{scenario}-A-default.wav"
                ub = unmatched_dir / f"{scenario}-B-{candidate}.wav"
                write_dithered_stereo(ua, rate, default_left, default_right, global_gain)
                write_dithered_stereo(ub, cand_rate, cand_left, cand_right, global_gain)
                entry["unmatched_a"] = str(ua)
                entry["unmatched_b"] = str(ub)
            pair_report.setdefault(candidate, {})[scenario] = entry
        del default_left, default_right

    # Export integrity: re-read every 16-bit file actually written.
    integrity = {"listening_files": 0, "unmatched16_files": 0, "float_files": 0,
                 "max_pair_rms_mismatch_db": 0.0, "max_listening_or_unmatched_peak_dbfs": -240.0,
                 "clipped_samples": 0, "all_stereo_48k_16bit": True,
                 "all_unmatched_common_gain": True, "issues": []}
    for scenario in scenarios:
        for candidate in CANDIDATES:
            entry = pair_report.get(candidate, {}).get(scenario)
            if not entry:
                continue
            a_info = read_pcm16_wav(pathlib.Path(entry["a"]))
            b_info = read_pcm16_wav(pathlib.Path(entry["b"]))
            for info in (a_info, b_info):
                integrity["listening_files"] += 1
                integrity["max_listening_or_unmatched_peak_dbfs"] = max(
                    integrity["max_listening_or_unmatched_peak_dbfs"], info["peak_dbfs"])
                integrity["clipped_samples"] += info["clipped"]
                if not (info["channels"] == 2 and info["sample_width"] == 2
                        and info["rate"] == 48000 and info["compression"] == "NONE"):
                    integrity["all_stereo_48k_16bit"] = False
            mismatch = abs(a_info["stereo_rms"] - b_info["stereo_rms"])
            if mismatch > 0:
                mismatch_db = abs(a_info["rms_dbfs"] - b_info["rms_dbfs"])
                integrity["max_pair_rms_mismatch_db"] = max(
                    integrity["max_pair_rms_mismatch_db"], mismatch_db)
            if not args.skip_unmatched:
                ua = read_pcm16_wav(pathlib.Path(entry["unmatched_a"]))
                ub = read_pcm16_wav(pathlib.Path(entry["unmatched_b"]))
                for info in (ua, ub):
                    integrity["unmatched16_files"] += 1
                    integrity["max_listening_or_unmatched_peak_dbfs"] = max(
                        integrity["max_listening_or_unmatched_peak_dbfs"], info["peak_dbfs"])
                    integrity["clipped_samples"] += info["clipped"]
                    if not (info["channels"] == 2 and info["sample_width"] == 2
                            and info["rate"] == 48000 and info["compression"] == "NONE"):
                        integrity["all_stereo_48k_16bit"] = False
    for variant in VARIANTS:
        for scenario in scenarios:
            if (float_dir / variant / f"{scenario}.wav").exists():
                integrity["float_files"] += 1
    if integrity["clipped_samples"] > 0:
        integrity["issues"].append("clipped 16-bit listening samples")
    if not integrity["all_stereo_48k_16bit"]:
        integrity["issues"].append("non stereo/48k/16bit listening file")
    if integrity["max_listening_or_unmatched_peak_dbfs"] >= -0.99:
        integrity["issues"].append("listening peak above -1 dBFS ceiling")
    if integrity["max_pair_rms_mismatch_db"] > 0.01:
        integrity["issues"].append("listening pair RMS mismatch > 0.01 dB")
    (output / "pair-integrity.json").write_text(json.dumps(integrity, indent=2) + "\n", encoding="utf-8")

    # Limiter: Phase A dynamics reference render + gain-recovery stems.
    limiter_dir = output / "limiter-stems"
    limiter_dir.mkdir(parents=True, exist_ok=True)
    limiter_gain = {}
    limiter_stem_tasks = []
    stem_variants = {
        "default": [],
        "dynamics-gentle": VARIANTS["dynamics-gentle"],
        "phase-a-dynamics": PHASE_A_DYNAMICS_FLAGS,
        "agc-weight0-reference": ["--audio-candidate", "--agc-correction", "0"],
    }
    for label, flags in stem_variants.items():
        wav = limiter_dir / label / "v8-limiter.wav"
        stems = limiter_dir / label / "stems"
        trace = limiter_dir / label / "v8-limiter.csv"
        if args.reuse and wav.exists() and trace.exists() and (stems / "post-mastering.wav").exists():
            continue
        limiter_stem_tasks.append((label, flags, wav, stems, trace))
    if limiter_stem_tasks:
        print(f"rendering {len(limiter_stem_tasks)} limiter stem runs", flush=True)
        def run_stem_task(task):
            label, flags, wav, stems, trace = task
            pathlib.Path(wav).parent.mkdir(parents=True, exist_ok=True)
            pathlib.Path(stems).mkdir(parents=True, exist_ok=True)
            command = [str(exe)] + SCENARIOS["v8-limiter"] + [
                "--threads", str(args.threads), "--rate", "48000",
                "--wav", str(wav), "--wav-f32", "--stem-dir", str(stems),
                "--trace", str(trace), "--audio-diagnostics",
            ] + flags
            result = subprocess.run(command, check=True, capture_output=True, text=True)
            (pathlib.Path(wav).parent / "render.log").write_text(
                " ".join(command) + "\n" + result.stdout, encoding="utf-8")
            return label, parse_diagnostics(result.stdout)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for label, diagnostics in pool.map(run_stem_task, limiter_stem_tasks):
                print(f"rendered limiter stems {label}", flush=True)
    default_limiter_stem_path = limiter_dir / "default" / "stems" / "post-mastering.wav"
    reference_limiter_stem_path = limiter_dir / "agc-weight0-reference" / "stems" / "post-mastering.wav"
    default_trace = trace_dir / "v8-limiter.csv"
    if default_limiter_stem_path.exists() and reference_limiter_stem_path.exists() and default_trace.exists():
        transitions = read_trace_limiter_transitions(default_trace)
        rate, dl, dr = read_float_wav(default_limiter_stem_path)
        default_mono = [(a + b) * 0.5 for a, b in zip(dl, dr)]
        rrate, rl, rr = read_float_wav(reference_limiter_stem_path)
        reference_mono = [(a + b) * 0.5 for a, b in zip(rl, rr)]
        for label in ("dynamics-gentle", "phase-a-dynamics"):
            stem_path = limiter_dir / label / "stems" / "post-mastering.wav"
            if not stem_path.exists():
                continue
            srate, cl, cr = read_float_wav(stem_path)
            cand_mono = [(a + b) * 0.5 for a, b in zip(cl, cr)]
            limiter_gain[label] = limiter_gain_ratio_metrics(
                default_mono, cand_mono, reference_mono, rate, transitions)
        # Phase A dynamics audio modulation from its limiter final WAV.
        pa_wav = limiter_dir / "phase-a-dynamics" / "v8-limiter.wav"
        if pa_wav.exists():
            prate, pl, pr = read_float_wav(pa_wav)
            limiter_modulation["phase-a-dynamics"] = limiter_envelope_modulation(
                [(a + b) * 0.5 for a, b in zip(pl, pr)], prate, 1.5)
            pa_metrics = analyze(prate, pl, pr)
            limiter_modulation["phase-a-dynamics"]["clipped_samples_float"] = pa_metrics["clipped_samples_float"]
    limiter_summary = {"envelope_modulation_10ms": limiter_modulation,
                       "gain_ratio_vs_default": limiter_gain}
    (output / "limiter-dynamics.json").write_text(json.dumps(limiter_summary, indent=2) + "\n", encoding="utf-8")

    # Resonance sweep diagnostics: default vs resonance-gentle.
    sweep_summary = {}
    if not args.skip_sweep:
        default_sweep = run_sweep(exe, output / "sweep-default", args.threads, args.reuse,
                                  "--audio-candidate", "default")
        gentle_sweep = run_sweep(exe, output / "sweep-resonance-gentle", args.threads, args.reuse,
                                 "--audio-candidate-resonance-gentle", "resonance-gentle")
        delta = {
            "peak_gain_db": gentle_sweep["peak_200_900_hz"]["gain_db"]
                             - default_sweep["peak_200_900_hz"]["gain_db"],
            "peak_to_neighbor_mean_dominance_db":
                gentle_sweep["peak_to_neighbor_mean_dominance_db"]
                - default_sweep["peak_to_neighbor_mean_dominance_db"],
        }
        for key in ("3000-4000", "4000-5000", "6000-7000"):
            if key in default_sweep["band_420_440_fraction_by_rpm"] and key in gentle_sweep["band_420_440_fraction_by_rpm"]:
                d = default_sweep["band_420_440_fraction_by_rpm"][key]
                g = gentle_sweep["band_420_440_fraction_by_rpm"][key]
                delta[f"{key}_mean_420_440_fraction"] = (
                    g["mean_band_420_440_fraction"] - d["mean_band_420_440_fraction"])
                delta[f"{key}_max_420_440_fraction"] = (
                    g["max_band_420_440_fraction"] - d["max_band_420_440_fraction"])
        sweep_summary = {"default": default_sweep, "resonance-gentle": gentle_sweep, "delta": delta}
    (output / "resonance-sweep.json").write_text(json.dumps(sweep_summary, indent=2) + "\n", encoding="utf-8")

    # Combo-spectral overlap with resonance-gentle and attack-gentle.
    def matched_delta_between(base_metrics, variant_metrics):
        mono_delta = variant_metrics["mono_rms_dbfs"] - base_metrics["mono_rms_dbfs"]
        octave = {
            key: variant_metrics["octave_bands_dbfs"][key] - base_metrics["octave_bands_dbfs"][key]
                 - mono_delta
            for key in OCTAVE_KEYS
        }
        bands = {
            key: variant_metrics["band_levels_dbfs"][key] - base_metrics["band_levels_dbfs"][key]
                 - mono_delta
            for key in LEGACY_BANDS
        }
        orders = {}
        base_orders = base_metrics.get("orders", {}).get("key_orders_dbfs") or {}
        variant_orders = variant_metrics.get("orders", {}).get("key_orders_dbfs") or {}
        if base_orders and variant_orders:
            orders = {key: variant_orders[key] - base_orders[key] - mono_delta
                      for key in base_orders if key in variant_orders}
        return {
            "band_1000_4000_matched_delta_db": bands.get("1000-4000_hz"),
            "band_4000_10000_matched_delta_db": bands.get("4000-10000_hz"),
            "band_420_445_matched_delta_db":
                variant_metrics["band_420_445_dbfs"] - base_metrics["band_420_445_dbfs"] - mono_delta,
            "octave_2000_matched_delta_db": octave.get("2000_hz"),
            "max_abs_matched_octave_db": max(abs(v) for v in octave.values()),
            "matched_order_delta_db": orders,
            "max_abs_matched_order_db": max((abs(v) for v in orders.values()), default=None),
        }

    combo_overlap = {"scenarios": {}, "aggregate": {}}
    if "spectral" in VARIANTS:
        for scenario in scenarios:
            variants = analysis.get(scenario, {})
            if not all(name in variants for name in ("default", "resonance-gentle",
                                                     "attack-gentle", "spectral")):
                continue
            d = variants["default"]
            r = variants["resonance-gentle"]
            a = variants["attack-gentle"]
            s = variants["spectral"]
            combo_vs_default = compare_to_default(d, s)
            res_vs_default = compare_to_default(d, r)
            atk_vs_default = compare_to_default(d, a)
            residual = {}
            for key in ("band_1000_4000_matched_delta_db", "band_4000_10000_matched_delta_db",
                        "band_420_445_matched_delta_db"):
                residual[key] = (combo_vs_default[key]
                                 - res_vs_default[key] - atk_vs_default[key])
            residual["octave_2000_matched_delta_db"] = (
                combo_vs_default["rms_matched_octave_delta_db"]["2000_hz"]
                - res_vs_default["rms_matched_octave_delta_db"]["2000_hz"]
                - atk_vs_default["rms_matched_octave_delta_db"]["2000_hz"])
            combo_overlap["scenarios"][scenario] = {
                "spectral_vs_resonance_gentle": matched_delta_between(r, s),
                "spectral_vs_attack_gentle": matched_delta_between(a, s),
                "additivity_residual_db": residual,
            }
        # Aggregate means/ranges of residuals and cross-variant deltas.
        if combo_overlap["scenarios"]:
            def collect(path):
                values = []
                for scenario_entry in combo_overlap["scenarios"].values():
                    node = scenario_entry
                    for key in path:
                        node = node.get(key, {}) if isinstance(node, dict) else {}
                    if isinstance(node, (int, float)):
                        values.append(node)
                return values if values else None
            aggregate = {}
            for label, path in (
                    ("spectral_vs_resonance_gentle_1k4k", ("spectral_vs_resonance_gentle", "band_1000_4000_matched_delta_db")),
                    ("spectral_vs_resonance_gentle_4k10k", ("spectral_vs_resonance_gentle", "band_4000_10000_matched_delta_db")),
                    ("spectral_vs_resonance_gentle_430", ("spectral_vs_resonance_gentle", "band_420_445_matched_delta_db")),
                    ("spectral_vs_resonance_gentle_2k", ("spectral_vs_resonance_gentle", "octave_2000_matched_delta_db")),
                    ("spectral_vs_attack_gentle_1k4k", ("spectral_vs_attack_gentle", "band_1000_4000_matched_delta_db")),
                    ("spectral_vs_attack_gentle_4k10k", ("spectral_vs_attack_gentle", "band_4000_10000_matched_delta_db")),
                    ("spectral_vs_attack_gentle_430", ("spectral_vs_attack_gentle", "band_420_445_matched_delta_db")),
                    ("spectral_vs_attack_gentle_2k", ("spectral_vs_attack_gentle", "octave_2000_matched_delta_db")),
                    ("residual_1k4k", ("additivity_residual_db", "band_1000_4000_matched_delta_db")),
                    ("residual_4k10k", ("additivity_residual_db", "band_4000_10000_matched_delta_db")),
                    ("residual_430", ("additivity_residual_db", "band_420_445_matched_delta_db")),
                    ("residual_2k", ("additivity_residual_db", "octave_2000_matched_delta_db"))):
                values = collect(path)
                if values:
                    aggregate[label] = {"mean": sum(values) / len(values),
                                        "min": min(values), "max": max(values)}
            combo_overlap["aggregate"] = aggregate
    (output / "combo-spectral-overlap.json").write_text(json.dumps(combo_overlap, indent=2) + "\n", encoding="utf-8")

    # 48/96 kHz warm-idle sample-rate check.
    rate_check = sample_rate_check(exe, output, args.threads, args)

    # Results, derived dynamics and Phase A reference summary.
    results = {}
    derived = {}
    for scenario in scenarios:
        entry = {"default": {k: v for k, v in analysis[scenario]["default"].items() if not k.startswith("_")},
                 "candidates": {}}
        for candidate in CANDIDATES:
            if candidate not in analysis[scenario]:
                continue
            entry["candidates"][candidate] = {
                "metrics": {k: v for k, v in analysis[scenario][candidate].items() if not k.startswith("_")},
                "comparison": compare_to_default(analysis[scenario]["default"],
                                                 analysis[scenario][candidate]),
            }
        results[scenario] = entry

    def window_of(name, scenario, key):
        if scenario not in results:
            return None
        if name == "default":
            return results[scenario]["default"].get("windows", {}).get(key)
        candidate = results[scenario]["candidates"].get(name)
        if not candidate:
            return None
        return candidate["metrics"].get("windows", {}).get(key)

    for variant in VARIANTS:
        item = {}
        full = window_of(variant, "v8-full-load", "last_second")
        idle = window_of(variant, "v8-warm-idle", "last_second")
        if full and idle:
            item["full_load_vs_warm_idle_rms_db"] = (
                full["stereo_rms_dbfs"] - idle["stereo_rms_dbfs"])
        gas_on = window_of(variant, "v8-rapid-rev", "gas_on")
        post_lift = window_of(variant, "v8-rapid-rev", "post_lift")
        tail = window_of(variant, "v8-rapid-rev", "tail")
        if gas_on and post_lift:
            item["rapid_rev_gas_on_vs_post_lift_rms_db"] = (
                gas_on["stereo_rms_dbfs"] - post_lift["stereo_rms_dbfs"])
        if gas_on and tail:
            item["rapid_rev_gas_on_vs_tail_rms_db"] = (
                gas_on["stereo_rms_dbfs"] - tail["stereo_rms_dbfs"])
        limiter = window_of(variant, "v8-limiter", "last_second")
        if limiter and idle:
            item["limiter_vs_warm_idle_rms_db"] = (
                limiter["stereo_rms_dbfs"] - idle["stereo_rms_dbfs"])
        derived[variant] = item

    report = {
        "baseline_description": "current default audioDefaultOptions() (conservative legacy-anchored preset)",
        "variants": VARIANTS,
        "phase_a_dynamics_reference": PHASE_A_DYNAMICS_FLAGS,
        "scenarios": scenarios,
        "threads": args.threads,
        "unmatched_common_gain_db": global_gain_db,
        "baseline_check": baseline_check,
        "issues": issues,
        "derived": derived,
        "limiter": limiter_summary,
        "resonance_sweep": sweep_summary,
        "combo_spectral_overlap": combo_overlap,
        "sample_rate_check": rate_check,
        "pair_integrity": integrity,
        "phase_a_reference": phase_a_reference_summary(args.phase_a_report),
        "pairs": pair_report,
        "results": results,
    }
    (output / "phase-b-report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    # Compact CSV and Markdown summary.
    rows = []
    for scenario in scenarios:
        if scenario not in results:
            continue
        for candidate in CANDIDATES:
            item = results[scenario]["candidates"].get(candidate)
            if not item:
                continue
            m = item["metrics"]
            c = item["comparison"]
            steady_window = next((key for key in ("last_second", "gas_on", "pre_cut")
                                  if key in c["window_band_matched_delta_db"]), None)
            steady_band = c["window_band_matched_delta_db"].get(steady_window, {})
            steady_oct = c["window_octave_matched_delta_db"].get(steady_window, {})
            orders = c.get("matched_order_delta_db") or {}
            rows.append({
                "scenario": scenario,
                "candidate": candidate,
                "rms_dbfs": round(m["stereo_rms_dbfs"], 3),
                "peak_dbfs": round(m["peak_dbfs"], 3),
                "true_peak_dbfs": round(m["true_peak_dbfs"], 3),
                "crest_db": round(m["crest_db"], 3),
                "d_rms_db": round(c["unmatched_rms_delta_db"], 3),
                "d_crest_db": round(c["crest_delta_db"], 3),
                "max_oct_matched_db": round(c["max_abs_rms_matched_octave_delta_db"], 3),
                "d_430_matched_db": round(c["band_420_445_matched_delta_db"], 3),
                "d_500_oct_matched_db": round(c["rms_matched_octave_delta_db"]["500_hz"], 3),
                "d_2k_oct_matched_db": round(c["rms_matched_octave_delta_db"]["2000_hz"], 3),
                "d_1k4k_matched_db": round(c["band_1000_4000_matched_delta_db"], 3),
                "d_4k10k_matched_db": round(c["band_4000_10000_matched_delta_db"], 3),
                "d_detail_balance_db": round(c["detail_balance_delta_db"], 3),
                "steady_window": steady_window or "",
                "steady_1k4k_matched_db": (round(steady_band.get("1000-4000_hz", 0.0), 3)
                                           if steady_band else ""),
                "steady_4k10k_matched_db": (round(steady_band.get("4000-10000_hz", 0.0), 3)
                                            if steady_band else ""),
                "steady_2k_oct_matched_db": (round(steady_oct.get("2000_hz", 0.0), 3)
                                             if steady_oct else ""),
                "steady_max_oct_matched_db": (round(max(abs(v) for v in steady_oct.values()), 3)
                                              if steady_oct else ""),
                "max_order_matched_db": round(max(abs(v) for v in orders.values()), 3) if orders else "",
                "limiter_p95_p5_db": (round(m["limiter_10ms_rms_p95_p5_settled_db"], 3)
                                      if "limiter_10ms_rms_p95_p5_settled_db" in m else ""),
                "clipped": m["clipped_samples_float"],
                "finite": int(m["finite"]),
            })
    if rows:
        with open(output / "phase-b-summary.csv", "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    lines = ["# Phase B gentle candidate objective summary", ""]
    lines.append(f"- Baseline check: {sum(1 for v in baseline_check.values() if v['bit_identical'])}/"
                 f"{len(baseline_check)} classical default PCM16 hashes bit-identical")
    lines.append(f"- Issues: {len(issues)}" + (": " + "; ".join(issues) if issues else ""))
    lines.append(f"- Common un-matched gain: {global_gain_db:+.2f} dB")
    lines.append(f"- Pair integrity: {integrity['listening_files']} matched 16-bit files, "
                 f"{integrity['unmatched16_files']} common-gain files, max pair RMS mismatch "
                 f"{integrity['max_pair_rms_mismatch_db']:.6f} dB, max peak "
                 f"{integrity['max_listening_or_unmatched_peak_dbfs']:.3f} dBFS, "
                 f"{integrity['clipped_samples']} clipped")
    lines.append("")
    lines.append("| Scenario | Candidate | dRMS dB | Crest Δ | 430 Δ | Whole 1–4k Δ | Whole 4–10k Δ | 2k oct Δ | Steady 1–4k Δ | Steady 4–10k Δ | Steady 2k Δ | Max order Δ | True peak dBFS | Limiter P95–P5 |")
    lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for row in rows:
        def fmt(value):
            return f"{value:+.2f}" if value != "" else "-"
        lines.append(f"| {row['scenario']} | {row['candidate']} | {row['d_rms_db']:+.2f} | "
                     f"{row['d_crest_db']:+.2f} | {row['d_430_matched_db']:+.2f} | "
                     f"{row['d_1k4k_matched_db']:+.2f} | {row['d_4k10k_matched_db']:+.2f} | "
                     f"{row['d_2k_oct_matched_db']:+.2f} | "
                     f"{fmt(row['steady_1k4k_matched_db'])} | "
                     f"{fmt(row['steady_4k10k_matched_db'])} | "
                     f"{fmt(row['steady_2k_oct_matched_db'])} | "
                     f"{fmt(row['max_order_matched_db'])} | "
                     f"{row['true_peak_dbfs']:.2f} | "
                     f"{row['limiter_p95_p5_db'] if row['limiter_p95_p5_db'] != '' else '-'} |")
    lines.append("")
    lines.append("## Derived dynamics (RMS dB, un-matched common reference)")
    lines.append("")
    for variant in VARIANTS:
        item = derived.get(variant, {})
        lines.append(f"- **{variant}**: " + ", ".join(f"{k}={v:+.2f}" for k, v in item.items()))
    lines.append("")
    lines.append("## Limiter modulation and gain recovery (v8-limiter)")
    lines.append("")
    lines.append("| Variant | Envelope peak Hz | 8.4/16.8/25.2 Hz mod dB | Envelope std dB | Gain ratio min/max dB | Effective weight pre→post | Entry 63%/90% s | Off-interval weight swing |")
    lines.append("|---|---:|---:|---:|---:|---|---:|---:|")
    for label in ("default", "dynamics-gentle", "phase-a-dynamics"):
        mod = limiter_modulation.get(label) or {}
        gain = limiter_gain.get(label) or {}
        amps = mod.get("modulation_amplitude_db", {})
        if label == "default":
            entry_str = "reference"
            ratio_str = "-"
            weight_str = "1.0"
            off_str = "-"
        else:
            entry_str = (f"{gain.get('entry_time_to_63pct_s'):.3f}/{gain.get('entry_time_to_90pct_s'):.3f}"
                         if gain.get("entry_time_to_63pct_s") is not None
                         and gain.get("entry_time_to_90pct_s") is not None else "-")
            ratio_str = (f"{gain.get('gain_ratio_min_db', 0):+.2f}/{gain.get('gain_ratio_max_db', 0):+.2f}"
                         if "gain_ratio_min_db" in gain else "-")
            weight_str = (f"{gain.get('pre_limiter_mean_effective_weight', 0):.3f}→"
                          f"{gain.get('post_engagement_mean_effective_weight', 0):.3f}"
                          if "pre_limiter_mean_effective_weight" in gain else "-")
            off_value = gain.get("limiter_off_interval_mean_weight_swing")
            off_str = f"{off_value:+.4f}" if off_value is not None else "-"
        lines.append(f"| {label} | {mod.get('peak_modulation_frequency_hz', 0):.2f} | "
                     f"{amps.get('8p4_hz', 0):+.2f}/{amps.get('16p8_hz', 0):+.2f}/"
                     f"{amps.get('25p2_hz', 0):+.2f} | {mod.get('envelope_std_db', 0):.2f} | "
                     f"{ratio_str} | {weight_str} | {entry_str} | {off_str} |")
    lines.append("")
    if sweep_summary:
        lines.append("## Resonance sweep (32 s sweep-8000, post-IR/pre-IR transfer)")
        lines.append("")
        lines.append("| Variant | Peak Hz | Peak dB | 280–360 Hz mean dB | 560–760 Hz mean dB | Peak-to-neighbor mean dB | 3–4k RPM 420–440 mean/max | 4–5k RPM mean/max | 6–7k RPM mean/max |")
        lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
        for label in ("default", "resonance-gentle"):
            sw = sweep_summary[label]
            shares = sw["band_420_440_fraction_by_rpm"]
            def share(key):
                item = shares.get(key, {})
                return (f"{item.get('mean_band_420_440_fraction', 0)*100:.1f}% / "
                        f"{item.get('max_band_420_440_fraction', 0)*100:.1f}%")
            lines.append(f"| {label} | {sw['peak_200_900_hz']['hz']:.2f} | "
                         f"{sw['peak_200_900_hz']['gain_db']:+.2f} | "
                         f"{sw['mean_gain_280_360_hz_db']:+.2f} | "
                         f"{sw['mean_gain_560_760_hz_db']:+.2f} | "
                         f"{sw['peak_to_neighbor_mean_dominance_db']:+.2f} | "
                         f"{share('3000-4000')} | {share('4000-5000')} | {share('6000-7000')} |")
        lines.append("")
    if combo_overlap.get("aggregate"):
        lines.append("## Combo-spectral overlap vs single gentle candidates (matched dB)")
        lines.append("")
        for key, item in combo_overlap["aggregate"].items():
            lines.append(f"- **{key}**: mean {item['mean']:+.2f}, range {item['min']:+.2f}..{item['max']:+.2f}")
        lines.append("")
    if rate_check:
        lines.append("## 48/96 kHz warm-idle check")
        lines.append("")
        lines.append("| Variant | RMS 48 → 96 dBFS | Peak 48/96 dBFS | 96–48 matched octave Δ (125/500/1k/2k/4k/8k Hz) | Clipped 48/96 |")
        lines.append("|---|---:|---|---|---|")
        for variant, item in rate_check.items():
            octs = item["matched_octave_delta_96_48_db"]
            oct_str = "/".join(f"{octs[k]:+.2f}" for k in ("125_hz", "500_hz", "1000_hz",
                                                           "2000_hz", "4000_hz", "8000_hz"))
            lines.append(f"| {variant} | {item['rms48']:.2f} → {item['rms96']:.2f} | "
                         f"{item['peak48']:.2f}/{item['peak96']:.2f} | {oct_str} | "
                         f"{item['clipped48']}/{item['clipped96']} |")
        lines.append("")
    (output / "phase-b-summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"issues={issues}", flush=True)
    print(f"report: {output / 'phase-b-report.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
