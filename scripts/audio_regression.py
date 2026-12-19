#!/usr/bin/env python3
"""Deterministic audio regression harness and A/B metrics for Kinetra.

Renders a representative matrix with the CLI, verifies repeatability
(bit-identical PCM), frame count, clipping, band/order levels, transient
envelopes, stereo ILD/ITD/correlation and 48/96 kHz alias residuals, and
compares against a stored golden baseline or an external reference recording.

Only the Python standard library is used.  Reference recordings stay outside
git under ignored captures/reference-audio/.
"""

import argparse
import array
import cmath
import csv
import hashlib
import json
import math
import pathlib
import struct
import subprocess
import sys
import wave

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import compare_alias, db, engine_orders, fft, rms

MATRIX = {
    "v8-start": ["--engine", "v8", "--scenario", "start", "--seconds", "2.4"],
    "v8-warm-idle": ["--engine", "v8", "--scenario", "warm-idle", "--seconds", "6"],
    "v8-cold-idle": ["--engine", "v8", "--scenario", "cold-idle", "--seconds", "6"],
    "v8-hold2500": ["--engine", "v8", "--scenario", "dyno-hold", "--target-rpm", "2500",
                    "--pedal", "0.18", "--seconds", "3.5"],
    "v8-hold4000": ["--engine", "v8", "--scenario", "dyno-hold", "--target-rpm", "4000",
                    "--pedal", "0.55", "--seconds", "3.5"],
    "v8-hold7800": ["--engine", "v8", "--scenario", "dyno-hold", "--target-rpm", "7800",
                    "--pedal", "1.0", "--seconds", "3.5"],
    "v8-limiter": ["--engine", "v8", "--scenario", "limiter", "--seconds", "5"],
    "v8-shutdown": ["--engine", "v8", "--scenario", "shutdown", "--seconds", "5"],
    "v8-rapid-rev": ["--engine", "v8", "--scenario", "rapid-rev", "--seconds", "4"],
    "v8-full-load": ["--engine", "v8", "--scenario", "full-load", "--seconds", "8"],
    "boxer6-hold4000": ["--engine", "boxer6", "--scenario", "dyno-hold", "--target-rpm", "4000",
                        "--pedal", "0.5", "--seconds", "3.5"],
    "inline4-hold4000": ["--engine", "inline4", "--scenario", "dyno-hold", "--target-rpm", "4000",
                         "--pedal", "0.5", "--seconds", "3.5"],
}
ALIAS_SCENARIOS = ["v8-warm-idle", "v8-hold4000", "v8-limiter"]
OCTAVE_CENTERS = [63, 125, 250, 500, 1000, 2000, 4000, 8000, 16000]


def read_wav(path, begin=0.0, end=None):
    """Read mono/stereo 16-bit PCM or up to 24-bit PCM WAV window."""
    with wave.open(str(path), "rb") as wav:
        rate = wav.getframerate()
        channels = wav.getnchannels()
        width = wav.getsampwidth()
        if channels not in (1, 2) or width not in (2, 3):
            raise ValueError(f"{path} requires mono/stereo 16- or 24-bit PCM")
        total = wav.getnframes()
        first = max(0, round(rate * begin))
        stop = total if end is None else min(total, round(rate * end))
        if first >= stop:
            raise ValueError(f"empty time range in {path}")
        wav.setpos(first)
        raw = wav.readframes(stop - first)
    if width == 2:
        values = array.array("h")
        values.frombytes(raw)
        if sys.byteorder != "little":
            values.byteswap()
        scale = 1.0 / 32768.0
        left = [v * scale for v in values[::channels]]
        right = [v * scale for v in values[1::channels]] if channels == 2 else left
    else:
        count = len(raw) // 3
        left = [0.0] * ((count + channels - 1) // channels)
        right = [0.0] * len(left)
        pos = 0
        for frame in range(len(left)):
            for channel in range(channels):
                b0, b1, b2 = raw[pos], raw[pos + 1], raw[pos + 2]
                pos += 3
                value = b0 | (b1 << 8) | (b2 << 16)
                if value & 0x800000:
                    value -= 0x1000000
                sample = value / 8388608.0
                if channel == 0:
                    left[frame] = sample
                else:
                    right[frame] = sample
        if channels == 1:
            right = left
    return rate, left, right, total


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest().upper()


def windowed_band_levels(mono, rate):
    """Average Hann-windowed band levels in dBFS (octave + legacy bands)."""
    n = 2048 if len(mono) >= 2048 else 1 << max(1, (len(mono) - 1).bit_length())
    if n < 16:
        return {}, {name: db(0.0) for name in ("20-80", "80-250", "250-1000", "1000-4000",
                                               "4000-10000", "10000-20000")}
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    mean_square_window = sum(w * w for w in window) / n
    starts = max(1, min(24, (len(mono) - n) // max(1, n // 2) + 1))
    stride = max(1, (len(mono) - n) // max(1, starts - 1)) if starts > 1 else 1
    bin_hz = rate / n
    octave_edges = [(c / math.sqrt(2), c * math.sqrt(2)) for c in OCTAVE_CENTERS]
    legacy = {"20-80": (20, 80), "80-250": (80, 250), "250-1000": (250, 1000),
              "1000-4000": (1000, 4000), "4000-10000": (4000, 10000),
              "10000-20000": (10000, 20000)}
    octave_power = [0.0] * len(octave_edges)
    legacy_power = {key: 0.0 for key in legacy}
    windows = 0
    for start in range(0, len(mono) - n + 1, stride):
        transformed = fft([mono[start + i] * window[i] for i in range(n)])
        # One-sided PSD scaled so total equals mean square of the windowed signal.
        power_scale = 2.0 / (n * n * mean_square_window)
        for k in range(1, n // 2):
            frequency = k * bin_hz
            energy = (transformed[k].real ** 2 + transformed[k].imag ** 2) * power_scale
            for j, (lo, hi) in enumerate(octave_edges):
                if lo <= frequency < hi:
                    octave_power[j] += energy
                    break
            for key, (lo, hi) in legacy.items():
                if lo <= frequency < hi:
                    legacy_power[key] += energy
                    break
        windows += 1
        if windows >= starts:
            break
    windows = max(1, windows)
    octaves = {f"{center}_hz": 10.0 * math.log10(max(1e-20, octave_power[i] / windows))
               for i, center in enumerate(OCTAVE_CENTERS)}
    bands = {f"{key}_hz": 10.0 * math.log10(max(1e-20, legacy_power[key] / windows))
             for key in legacy}
    return octaves, bands


def transient_metrics(mono, rate):
    block = max(1, round(rate * 0.01))
    levels = []
    for i in range(0, len(mono) - block + 1, block):
        levels.append(db(rms(mono[i:i + block])))
    if len(levels) < 2:
        return {}
    rises = [levels[i + 1] - levels[i] for i in range(len(levels) - 1)]
    start = len(levels) // 4
    stop = max(start + 1, 3 * len(levels) // 4)
    middle = levels[start:stop]
    mean_mid = sum(middle) / len(middle)
    pump = math.sqrt(sum((x - mean_mid) ** 2 for x in middle) / len(middle))
    return {
        "envelope_10ms_peak_dbfs": max(levels),
        "envelope_10ms_floor_dbfs": min(levels),
        "max_rise_db_per_10ms": max(rises),
        "max_fall_db_per_10ms": -min(rises),
        "mid_envelope_std_db": pump,
    }


def stereo_metrics(left, right, rate):
    l_rms = rms(left)
    r_rms = rms(right)
    ild = db(l_rms) - db(r_rms)
    mean_l = sum(left) / len(left)
    mean_r = sum(right) / len(right)
    l0 = [x - mean_l for x in left]
    r0 = [x - mean_r for x in right]
    denom = math.sqrt(max(1e-30, sum(x * x for x in l0) * sum(x * x for x in r0)))
    corr = sum(a * b for a, b in zip(l0, r0)) / denom
    # Coarse ITD from a downsampled mid-file window: lag resolution 4 samples.
    step = 4
    chunk = min(len(l0) // 2, rate)  # up to one second
    first = max(0, (len(l0) - chunk) // 2)
    a = l0[first:first + chunk:step]
    b_samples = r0[first:first + chunk:step]
    best = (-1.0, 0)
    for lag in range(-12, 13):
        if lag >= 0:
            x = a[lag:]
            y = b_samples[:len(b_samples) - lag]
        else:
            x = a[:len(a) + lag]
            y = b_samples[-lag:]
        if not x or len(x) != len(y):
            continue
        cross = sum(u * v for u, v in zip(x, y))
        norm = math.sqrt(max(1e-30, sum(u * u for u in x) * sum(v * v for v in y)))
        if cross / norm > best[0]:
            best = (cross / norm, lag)
    return {
        "left_rms_dbfs": db(l_rms),
        "right_rms_dbfs": db(r_rms),
        "ild_db": ild,
        "stereo_correlation": max(-1.0, min(1.0, corr)),
        "itd_samples_approx": best[1] * step,
        "itd_ms_approx": best[1] * step / rate * 1000.0,
    }


def analyze_wave(path, trace=None, expected_time=None):
    rate, left, right, total_frames = read_wav(path)
    mono = [(a + b) * 0.5 for a, b in zip(left, right)]
    combined_rms = math.sqrt((rms(left) ** 2 + rms(right) ** 2) * 0.5)
    peak = max(max(map(abs, left)), max(map(abs, right)))
    clipped = sum(abs(a) >= 32767 / 32768 or abs(b) >= 32767 / 32768 for a, b in zip(left, right))
    octaves, bands = windowed_band_levels(mono, rate)
    report = {
        "sample_rate_hz": rate,
        "frames": len(mono),
        "duration_s": len(mono) / rate,
        "stereo_rms_dbfs": db(combined_rms),
        "mono_rms_dbfs": db(rms(mono)),
        "peak_dbfs": db(peak),
        "crest_db": db(peak) - db(combined_rms),
        "clipped_frames": clipped,
        "octave_bands_dbfs": octaves,
        "band_levels_dbfs": bands,
        "transient": transient_metrics(mono, rate),
        "stereo": stereo_metrics(left, right, rate),
        "top_nyquist_octave_power_fraction": None,
    }
    # High-band energy fraction from the same averaged spectrum.
    if len(mono) >= 2048:
        n = 2048
        window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
        high = total = 0.0
        for start in range(0, max(1, len(mono) - n + 1), max(1, len(mono) // 16)):
            if start + n > len(mono):
                break
            spectrum = fft([mono[start + i] * window[i] for i in range(n)])
            for k in range(1, n // 2):
                energy = abs(spectrum[k]) ** 2
                total += energy
                if k >= n // 4:
                    high += energy
        report["top_nyquist_octave_power_fraction"] = high / max(1e-30, total)
    if expected_time is None and trace is not None and trace.exists():
        with open(trace, newline="", encoding="utf-8-sig") as handle:
            rows = csv.DictReader(handle)
            last_time = None
            for row in rows:
                last_time = float(row["time_s"])
        if last_time is not None:
            expected_time = last_time + 0.00025  # trace rows are emitted every 0.25 ms
    if expected_time is not None:
        expected = round(expected_time * rate)
        report["expected_time_s"] = expected_time
        report["expected_frames"] = expected
        report["frame_count_error"] = len(mono) - expected
    if trace is not None and trace.exists():
        orders = engine_orders(trace, mono, rate, 0.0, len(mono) / rate)
        if orders is not None:
            harmonic = orders.get("harmonic_order_dbfs", {})
            report["orders"] = {
                "cycles": orders.get("cycles", 0),
                "cycle_rms_cv": orders.get("cycle_rms_cv"),
                "key_orders_dbfs": {key: harmonic[key] for key in
                                    ("0.5", "1.0", "1.5", "2.0", "3.0", "4.0", "6.0", "8.0")
                                    if key in harmonic},
            }
    return report


def render(exe, args, wav, trace, log, rate, threads, extra):
    command = [str(exe.resolve())] + args + [
        "--threads", str(threads), "--rate", str(rate), "--wav", str(wav), "--trace", str(trace)
    ] + extra
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    log.write_text(" ".join(command) + "\n" + result.stdout + result.stderr, encoding="utf-8")
    return result.stdout


def compare_metrics(base, candidate, band_tol, order_tol, label):
    issues = []
    max_band_delta = 0.0
    for key, value in base.get("octave_bands_dbfs", {}).items():
        other = candidate.get("octave_bands_dbfs", {}).get(key)
        if other is None:
            continue
        delta = other - value
        max_band_delta = max(max_band_delta, abs(delta))
        if band_tol is not None and abs(delta) > band_tol:
            issues.append(f"{label} octave {key} delta {delta:+.2f} dB exceeds {band_tol} dB")
    max_order_delta = 0.0
    for key, value in base.get("orders", {}).get("key_orders_dbfs", {}).items():
        other = candidate.get("orders", {}).get("key_orders_dbfs", {}).get(key)
        if other is None:
            continue
        delta = other - value
        max_order_delta = max(max_order_delta, abs(delta))
        if order_tol is not None and abs(delta) > order_tol:
            issues.append(f"{label} order {key} delta {delta:+.2f} dB exceeds {order_tol} dB")
    return {"max_octave_band_delta_db": max_band_delta,
            "max_key_order_delta_db": max_order_delta,
            "issues": issues}


def reference_compare(candidate_path, reference_path, reference_begin, reference_end,
                      candidate_begin=0.0, candidate_end=None):
    candidate = analyze_wave(candidate_path)
    if candidate_begin or candidate_end is not None:
        rate, left, right, _ = read_wav(candidate_path, candidate_begin, candidate_end)
        mono = [(a + b) * 0.5 for a, b in zip(left, right)]
        candidate_octaves, candidate_bands = windowed_band_levels(mono, rate)
        candidate["octave_bands_dbfs"] = candidate_octaves
        candidate["band_levels_dbfs"] = candidate_bands
        candidate["mono_rms_dbfs"] = db(rms(mono))
    reference = analyze_wave(reference_path) if reference_begin == 0 and reference_end is None else None
    if reference is None:
        rate, left, right, _ = read_wav(reference_path, reference_begin, reference_end)
        mono = [(a + b) * 0.5 for a, b in zip(left, right)]
        octaves, bands = windowed_band_levels(mono, rate)
        reference = {
            "sample_rate_hz": rate,
            "frames": len(mono),
            "duration_s": len(mono) / rate,
            "stereo_rms_dbfs": db(math.sqrt((rms(left) ** 2 + rms(right) ** 2) * 0.5)),
            "mono_rms_dbfs": db(rms(mono)),
            "peak_dbfs": db(max(max(map(abs, left)), max(map(abs, right)))),
            "clipped_frames": sum(abs(a) >= 32767 / 32768 or abs(b) >= 32767 / 32768
                                  for a, b in zip(left, right)),
            "octave_bands_dbfs": octaves,
            "band_levels_dbfs": bands,
            "transient": transient_metrics(mono, rate),
            "stereo": stereo_metrics(left, right, rate),
        }
    gain = candidate["mono_rms_dbfs"] - reference["mono_rms_dbfs"]
    return {
        "reference_gain_to_match_db": gain,
        "rms_matched_octave_delta_db": {
            key: candidate["octave_bands_dbfs"][key] - reference["octave_bands_dbfs"][key] - gain
            for key in candidate["octave_bands_dbfs"] if key in reference["octave_bands_dbfs"]
        },
        "rms_matched_band_delta_db": {
            key: candidate["band_levels_dbfs"][key] - reference["band_levels_dbfs"][key] - gain
            for key in candidate["band_levels_dbfs"] if key in reference["band_levels_dbfs"]
        },
        "candidate": candidate,
        "reference": reference,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=pathlib.Path)
    parser.add_argument("--output", type=pathlib.Path, default=pathlib.Path("captures/audio-regression"))
    parser.add_argument("--label", default="legacy")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--scenario", action="append", choices=sorted(MATRIX))
    parser.add_argument("--audio-args", default="", help="Extra CLI audio options (quoted string)")
    parser.add_argument("--rate", type=int, choices=(48000, 96000), default=48000)
    parser.add_argument("--no-repeat", action="store_true")
    parser.add_argument("--alias", action="store_true", help="Render 48/96 pairs and report alias residual")
    parser.add_argument("--alias-scenario", action="append", choices=sorted(MATRIX))
    parser.add_argument("--write-baseline", type=pathlib.Path)
    parser.add_argument("--baseline", type=pathlib.Path)
    parser.add_argument("--band-tolerance-db", type=float)
    parser.add_argument("--order-tolerance-db", type=float)
    parser.add_argument("--matched-audio", type=pathlib.Path,
                        help="Level-matched stereo listening pairs when --baseline is also given")
    parser.add_argument("--compare-reference", type=pathlib.Path)
    parser.add_argument("--reference-file", type=pathlib.Path)
    parser.add_argument("--reference-begin", type=float, default=0.0)
    parser.add_argument("--reference-end", type=float)
    parser.add_argument("--candidate-begin", type=float, default=0.0)
    parser.add_argument("--candidate-end", type=float)
    parser.add_argument("--json", type=pathlib.Path)
    args = parser.parse_args()

    if args.compare_reference:
        if not args.reference_file:
            parser.error("--compare-reference requires --reference-file")
        report = reference_compare(args.compare_reference, args.reference_file,
                                   args.reference_begin, args.reference_end,
                                   args.candidate_begin, args.candidate_end)
        serialized = json.dumps(report, indent=2) + "\n"
        if args.json:
            args.json.write_text(serialized, encoding="utf-8")
        else:
            print(serialized, end="")
        return 0

    if not args.exe:
        parser.error("--exe is required for rendering")
    args.output.mkdir(parents=True, exist_ok=True)
    extra = args.audio_args.split() if args.audio_args else []
    names = args.scenario or list(MATRIX)
    summary = {"label": args.label, "audio_args": extra, "rate": args.rate, "scenarios": {}}
    baseline = json.loads(args.baseline.read_text(encoding="utf-8")) if args.baseline else None
    issues = []
    for name in names:
        render_args = MATRIX[name]
        wav = args.output / f"{name}.wav"
        trace = args.output / f"{name}.csv"
        log = args.output / f"{name}.log"
        output = render(args.exe, render_args, wav, trace, log, args.rate, args.threads, extra)
        expected_time = None
        for token in output.split():
            if token.startswith("sim_s="):
                expected_time = float(token.split("=", 1)[1])
        hash_one = sha256(wav)
        repeat_identical = None
        if not args.no_repeat:
            wav2 = args.output / f"{name}.repeat.wav"
            trace2 = args.output / f"{name}.repeat.csv"
            log2 = args.output / f"{name}.repeat.log"
            render(args.exe, render_args, wav2, trace2, log2, args.rate, args.threads, extra)
            repeat_identical = sha256(wav2) == hash_one
            wav2.unlink(missing_ok=True)
            trace2.unlink(missing_ok=True)
            if not repeat_identical:
                issues.append(f"{name}: repeated render is not bit-identical")
        metrics = analyze_wave(wav, trace, expected_time)
        metrics["wav_sha256"] = hash_one
        metrics["repeat_bit_identical"] = repeat_identical
        if metrics["clipped_frames"] != 0:
            issues.append(f"{name}: {metrics['clipped_frames']} clipped frames")
        if metrics.get("frame_count_error") is not None and abs(metrics["frame_count_error"]) > 2:
            issues.append(f"{name}: frame count error {metrics['frame_count_error']} exceeds 2 samples")
        if args.rate == 48000 and metrics["peak_dbfs"] >= -0.02:
            issues.append(f"{name}: peak {metrics['peak_dbfs']:.3f} dBFS too close to full scale")
        comparison = None
        if baseline and name in baseline.get("scenarios", {}):
            base = baseline["scenarios"][name]
            comparison = compare_metrics(base, metrics, args.band_tolerance_db,
                                         args.order_tolerance_db, name)
            metrics["baseline_wav_sha256"] = base.get("wav_sha256")
            metrics["baseline_bit_identical"] = base.get("wav_sha256") == hash_one
            metrics["baseline_frame_delta"] = metrics["frames"] - base["frames"]
            if abs(metrics["baseline_frame_delta"]) > 2:
                issues.append(f"{name}: baseline frame delta {metrics['baseline_frame_delta']}")
            issues.extend(comparison["issues"])
        else:
            comparison = None
        summary["scenarios"][name] = metrics
        if comparison is not None:
            summary["scenarios"][name]["comparison"] = comparison
        print(f"{name}: frames={metrics['frames']} peak={metrics['peak_dbfs']:.2f} dBFS "
              f"rms={metrics['stereo_rms_dbfs']:.2f} dBFS clipped={metrics['clipped_frames']} "
              f"repeat={repeat_identical}", flush=True)
        if comparison:
            print(f"  baseline: bit_identical={metrics['baseline_bit_identical']} "
                  f"max_octave_delta={comparison['max_octave_band_delta_db']:.2f} dB "
                  f"max_order_delta={comparison['max_key_order_delta_db']:.2f} dB", flush=True)
        if args.matched_audio and baseline and name in baseline.get("scenarios", {}):
            # Level-matched mono pair for human A/B listening.
            base_wav = args.output.parent / "baseline-audio" / f"{name}.wav"
            if base_wav.exists():
                write_matched_pair(args.matched_audio, base_wav, wav, name)
    if args.alias:
        alias_names = args.alias_scenario or ALIAS_SCENARIOS
        summary["alias"] = {}
        for name in alias_names:
            if name not in MATRIX:
                continue
            wav48 = args.output / f"{name}.wav"
            trace48 = args.output / f"{name}.csv"
            if args.rate != 48000:
                wav48 = args.output / f"{name}-48k.wav"
                trace48 = args.output / f"{name}-48k.csv"
                render(args.exe, MATRIX[name], wav48, trace48, args.output / f"{name}-48k.log",
                       48000, args.threads, extra)
            wav96 = args.output / f"{name}-96k.wav"
            trace96 = args.output / f"{name}-96k.csv"
            render(args.exe, MATRIX[name], wav96, trace96, args.output / f"{name}-96k.log",
                   96000, args.threads, extra)
            duration = analyze_wave(wav48)["duration_s"]
            begin = min(1.0, duration * 0.45)
            end = max(begin + 0.25, duration - 0.15)
            result = compare_alias(wav48, wav96, begin, end)
            result["relative_to_reference_db"] = result["residual_dbfs"] - result["reference_rms_dbfs"]
            result["window_begin_s"] = begin
            result["window_end_s"] = end
            if wav48.exists() and trace48.exists():
                info48 = analyze_wave(wav48)
                info96 = analyze_wave(wav96)
                result["high_band_power_fraction_48k"] = info48["top_nyquist_octave_power_fraction"]
                result["high_band_power_fraction_96k"] = info96["top_nyquist_octave_power_fraction"]
            summary["alias"][name] = result
            print(f"alias {name}: residual={result['residual_dbfs']:.2f} dBFS "
                  f"reference={result['reference_rms_dbfs']:.2f} dBFS "
                  f"relative={result['relative_to_reference_db']:.2f} dB", flush=True)
    summary["issues"] = issues
    if args.write_baseline:
        args.write_baseline.parent.mkdir(parents=True, exist_ok=True)
        args.write_baseline.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if issues:
        for issue in issues:
            print("ISSUE:", issue, file=sys.stderr)
        return 1
    return 0


def write_matched_pair(directory, baseline_wav, candidate_wav, name):
    """Legacy mono 16-bit pair helper retained for old metric tooling.

    It cannot recover precision from a quiet 16-bit candidate: it scales both
    clips down to the lower adjusted RMS and can leave both near the noise
    floor. For listening use scripts/audio_isolation.py with float renders.
    """
    directory.mkdir(parents=True, exist_ok=True)
    clips = []
    for label, path in (("legacy", baseline_wav), ("candidate", candidate_wav)):
        rate, left, right, _ = read_wav(path)
        mono = [(a + b) * 0.5 for a, b in zip(left, right)]
        if len(mono) < 4:
            continue
        level = rms(mono)
        if level < 1 / 32768:
            continue
        peak = max(map(abs, mono))
        clips.append((label, rate, mono, level, peak))
    if not clips:
        return
    target = min(min(level, level * 10 ** (-1 / 20) / peak) for _, _, _, level, peak in clips)
    for label, rate, mono, level, _ in clips:
        gain = target / level
        samples = array.array("h", (max(-32768, min(32767, round(x * gain * 32768))) for x in mono))
        if sys.byteorder != "little":
            samples.byteswap()
        target_path = directory / f"{name}-{label}.wav"
        with wave.open(str(target_path), "wb") as output:
            output.setparams((1, 2, rate, 0, "NONE", "not compressed"))
            output.writeframes(samples.tobytes())


if __name__ == "__main__":
    raise SystemExit(main())
