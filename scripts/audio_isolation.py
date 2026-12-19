#!/usr/bin/env python3
"""Render and compare float-exact audio variants for candidate isolation.

All renders request 32-bit float WAV output from the CLI (`--wav-f32`), so
level matching and stereo 16-bit listening-pair export happen in the float
domain before quantization. Listening pairs use deterministic TPDF dither and
a common RMS target with a -1 dBFS peak ceiling; a quiet 16-bit render is never
amplified after quantization.

Only the Python standard library is used. Outputs stay in ignored captures/.
"""

import argparse
import array
import concurrent.futures
import csv
import json
import math
import pathlib
import re
import struct
import subprocess
import sys
import wave

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import db, engine_orders, fft, rms
from audio_regression import (MATRIX, OCTAVE_CENTERS, stereo_metrics, transient_metrics)

DEFAULT_VARIANTS = {
    "legacy": ["--audio-legacy"],
    "mastering-fixed": ["--audio-legacy", "--mastering", "fixed"],
    "gate-state": ["--audio-legacy", "--gate", "state"],
    "propagation-path": ["--audio-legacy", "--propagation", "path"],
    "noise-state": ["--audio-legacy", "--noise", "state"],
    "noise-state-nomix": ["--audio-legacy", "--noise", "state", "--load-mix", "off"],
    "source-outlet-procedural": ["--audio-legacy", "--source", "outlet-radiation"],
    "dry-ir": ["--audio-legacy", "--exhaust-ir", "dry"],
    "source-outlet-dry": ["--audio-legacy", "--source", "outlet-radiation", "--exhaust-ir", "dry"],
    "directivity": ["--audio-legacy", "--directivity"],
    "notches-none": ["--audio-legacy", "--notches", "none"],
    "rate-hardening": ["--audio-legacy", "--rate-hardening"],
    "combo-gate-path": ["--audio-legacy", "--gate", "state", "--propagation", "path"],
    "candidate-safe": ["--audio-candidate"],
    "candidate-full": ["--audio-candidate-full"],
}


def read_float_wav(path):
    raw = pathlib.Path(path).read_bytes()
    if raw[:4] != b"RIFF" or raw[8:12] != b"WAVE":
        raise ValueError(f"not RIFF/WAVE: {path}")
    fmt = channels = rate = bits = None
    data = None
    pos = 12
    while pos + 8 <= len(raw):
        tag = raw[pos:pos + 4]
        size = struct.unpack_from("<I", raw, pos + 4)[0]
        body = pos + 8
        if tag == b"fmt ":
            fmt, channels, rate, _, _, bits = struct.unpack_from("<HHIIHH", raw, body)
        elif tag == b"data":
            data = raw[body:body + size]
            break
        pos = body + size + (size & 1)
    if data is None or fmt not in (1, 3):
        raise ValueError(f"unsupported WAV: {path}")
    if fmt == 3 and bits == 32:
        values = array.array("f")
        values.frombytes(data)
        if sys.byteorder != "little":
            values.byteswap()
        left = list(values[0::channels])
        right = list(values[1::channels]) if channels == 2 else left
    elif fmt == 1 and bits == 16:
        values = array.array("h")
        values.frombytes(data)
        if sys.byteorder != "little":
            values.byteswap()
        left = [v / 32768.0 for v in values[0::channels]]
        right = ([v / 32768.0 for v in values[1::channels]]
                 if channels == 2 else left)
    else:
        raise ValueError(f"unsupported WAV format {fmt}/{bits}: {path}")
    return rate, left, right


def band_levels(mono, rate, max_windows=8):
    n = 2048 if len(mono) >= 2048 else 1 << max(1, (len(mono) - 1).bit_length())
    if n < 16:
        names = [f"{c}_hz" for c in OCTAVE_CENTERS]
        return {name: db(0.0) for name in names}
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    mean_square_window = sum(w * w for w in window) / n
    starts = max(1, min(max_windows, (len(mono) - n) // max(1, n // 2) + 1))
    stride = max(1, (len(mono) - n) // max(1, starts - 1)) if starts > 1 else 1
    bin_hz = rate / n
    edges = [(c / math.sqrt(2), c * math.sqrt(2)) for c in OCTAVE_CENTERS]
    power = [0.0] * len(edges)
    windows = 0
    for start in range(0, len(mono) - n + 1, stride):
        transformed = fft([mono[start + i] * window[i] for i in range(n)])
        scale = 2.0 / (n * n * mean_square_window)
        for k in range(1, n // 2):
            frequency = k * bin_hz
            energy = (transformed[k].real ** 2 + transformed[k].imag ** 2) * scale
            for j, (lo, hi) in enumerate(edges):
                if lo <= frequency < hi:
                    power[j] += energy
                    break
        windows += 1
        if windows >= starts:
            break
    windows = max(1, windows)
    return {f"{center}_hz": 10.0 * math.log10(max(1e-20, power[i] / windows))
            for i, center in enumerate(OCTAVE_CENTERS)}


def percentile(sorted_values, fraction):
    if not sorted_values:
        return 0.0
    position = fraction * (len(sorted_values) - 1)
    lower = int(math.floor(position))
    upper = min(len(sorted_values) - 1, lower + 1)
    weight = position - lower
    return sorted_values[lower] * (1 - weight) + sorted_values[upper] * weight


def window_rms_db(mono, rate, begin=0.0, end=None):
    first = max(0, round(begin * rate))
    stop = len(mono) if end is None else min(len(mono), round(end * rate))
    if stop <= first:
        return None
    return db(rms(mono[first:stop]))


def rms_10ms_p95_minus_p5_db(mono, rate, begin=0.0, end=None):
    first = max(0, round(begin * rate))
    stop = len(mono) if end is None else min(len(mono), round(end * rate))
    block = max(1, round(rate * 0.01))
    levels = []
    for start in range(first, stop - block + 1, block):
        levels.append(db(rms(mono[start:start + block])))
    if len(levels) < 2:
        return 0.0
    levels.sort()
    return percentile(levels, 0.95) - percentile(levels, 0.05)


def analyze(rate, left, right):
    mono = [(a + b) * 0.5 for a, b in zip(left, right)]
    stereo_rms = math.sqrt((rms(left) ** 2 + rms(right) ** 2) * 0.5)
    peak = max(max(map(abs, left)), max(map(abs, right)))
    clipped = sum(abs(a) >= 1.0 or abs(b) >= 1.0 for a, b in zip(left, right))
    peak_index = max(range(len(mono)), key=lambda i: abs(mono[i])) if mono else 0
    return {
        "sample_rate_hz": rate,
        "frames": len(mono),
        "duration_s": len(mono) / rate,
        "stereo_rms_dbfs": db(stereo_rms),
        "mono_rms_dbfs": db(rms(mono)),
        "peak_dbfs": db(peak),
        "crest_db": db(peak) - db(stereo_rms),
        "peak_time_s": peak_index / rate,
        "clipped_samples_float": clipped,
        "octave_bands_dbfs": band_levels(mono, rate),
        "transient": transient_metrics(mono, rate),
        "stereo": stereo_metrics(left, right, rate),
        "stereo_rms": stereo_rms,
        "mono_rms": rms(mono),
        "peak": peak,
    }


def parse_diagnostics(stdout):
    result = {}
    for line in stdout.splitlines():
        if line.startswith("audio_diag "):
            for token in line.split()[1:]:
                if "=" in token:
                    key, value = token.split("=", 1)
                    result[key] = value
        elif line.startswith("audio_frames="):
            for token in line.split():
                if "=" in token:
                    key, value = token.split("=", 1)
                    try:
                        result[key] = float(value)
                    except ValueError:
                        result[key] = value
        elif line.startswith("sim_s="):
            for token in line.split():
                if "=" in token:
                    key, value = token.split("=", 1)
                    try:
                        result[key] = float(value)
                    except ValueError:
                        result[key] = value
    return result


def render_one(command):
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    return parse_diagnostics(result.stdout)


def write_dithered_stereo(path, rate, left, right, gain):
    """Quantize stereo to 16-bit with deterministic TPDF dither."""
    mask = 0xFFFFFFFF
    state = 0x9E3779B9

    def noise():
        nonlocal state
        state = (state * 1664525 + 1013904223) & mask
        a = (state >> 8) / 16777216.0
        state = (state * 1664525 + 1013904223) & mask
        b = (state >> 8) / 16777216.0
        return a - b

    samples = array.array("h")
    append = samples.append
    for l, r in zip(left, right):
        ql = max(-32768, min(32767, round(l * gain * 32768.0 + noise())))
        qr = max(-32768, min(32767, round(r * gain * 32768.0 + noise())))
        append(ql)
        append(qr)
    if sys.byteorder != "little":
        samples.byteswap()
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as output:
        output.setparams((2, 2, rate, 0, "NONE", "not compressed"))
        output.writeframes(samples.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--report", type=pathlib.Path)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--scenario", action="append", choices=sorted(MATRIX))
    parser.add_argument("--variant", action="append",
                        help="name=arg arg ... (repeatable; overrides default set)")
    parser.add_argument("--variants-file", type=pathlib.Path,
                        help="JSON object mapping variant name to argument list")
    parser.add_argument("--orders", action="store_true")
    parser.add_argument("--no-pairs", action="store_true")
    parser.add_argument("--float-dir", type=pathlib.Path,
                        help="Keep/reuse float renders under this directory")
    args = parser.parse_args()

    variants = {}
    if args.variants_file:
        variants = json.loads(args.variants_file.read_text(encoding="utf-8"))
    elif args.variant:
        for item in args.variant:
            name, _, rest = item.partition("=")
            variants[name] = rest.split() if rest.strip() else []
    else:
        variants = dict(DEFAULT_VARIANTS)
    if "legacy" not in variants:
        variants = {"legacy": ["--audio-legacy"], **variants}
    names = list(variants)
    if "legacy" in names and names[0] != "legacy":
        names.remove("legacy")
        names.insert(0, "legacy")
    scenarios = args.scenario or list(MATRIX)
    float_dir = args.float_dir or (args.output / "float")
    float_dir.mkdir(parents=True, exist_ok=True)
    exe = args.exe.resolve()
    trace_dir = args.output / "traces"
    trace_dir.mkdir(parents=True, exist_ok=True)

    def command(name, scenario, wav, trace):
        cmd = [str(exe)] + MATRIX[scenario] + [
            "--threads", str(args.threads), "--rate", "48000",
            "--wav", str(wav), "--wav-f32", "--audio-diagnostics",
        ]
        if trace is not None:
            cmd += ["--trace", str(trace)]
        cmd += variants[name]
        return cmd

    metadata = {}
    tasks = []
    for scenario in scenarios:
        legacy_wav = float_dir / "legacy" / f"{scenario}.wav"
        legacy_trace = trace_dir / f"{scenario}.csv"
        if not legacy_wav.exists() or not legacy_trace.exists():
            legacy_wav.parent.mkdir(parents=True, exist_ok=True)
            tasks.append(("legacy", scenario, legacy_wav, legacy_trace, legacy_trace))
        for name in names:
            if name == "legacy":
                continue
            wav = float_dir / name / f"{scenario}.wav"
            if not wav.exists():
                wav.parent.mkdir(parents=True, exist_ok=True)
                tasks.append((name, scenario, wav, None, trace_dir / f"{scenario}.csv"))

    def run_task(task):
        name, scenario, wav, trace, _ = task
        info = render_one(command(name, scenario, wav, trace))
        return (name, scenario, info)

    if tasks:
        print(f"rendering {len(tasks)} float variant/scenario runs with {args.jobs} jobs",
              flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for name, scenario, info in pool.map(run_task, tasks):
                metadata.setdefault(name, {})[scenario] = info
                print(f"rendered {name} {scenario} audio_s={info.get('audio_s')} "
                      f"wall_s={info.get('wall_s')}", flush=True)
    # Attach metadata from existing renders if any were reused: parse from a
    # small cache file when present.
    cache_path = args.output / "metadata.json"
    cached = {}
    if cache_path.exists():
        cached = json.loads(cache_path.read_text(encoding="utf-8"))
    for name in names:
        for scenario in scenarios:
            metadata.setdefault(name, {}).setdefault(scenario, {})
            if not metadata[name][scenario] and cached.get(name, {}).get(scenario):
                metadata[name][scenario] = cached[name][scenario]
    cache_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")

    report = {"variants": variants, "scenarios": {}, "pairs": {}}
    for scenario in scenarios:
        legacy_rate, legacy_left, legacy_right = read_float_wav(
            float_dir / "legacy" / f"{scenario}.wav")
        legacy = analyze(legacy_rate, legacy_left, legacy_right)
        legacy_trace = trace_dir / f"{scenario}.csv"
        legacy_orders = None
        if args.orders and legacy_trace.exists():
            mono = [(a + b) * 0.5 for a, b in zip(legacy_left, legacy_right)]
            legacy_orders = engine_orders(legacy_trace, mono, legacy_rate, 0.0,
                                          len(mono) / legacy_rate)
        scenario_report = {"legacy": legacy, "variants": {}}
        for name in names:
            if name == "legacy":
                continue
            path = float_dir / name / f"{scenario}.wav"
            if not path.exists():
                continue
            rate, left, right = read_float_wav(path)
            info = analyze(rate, left, right)
            # Candidate gain to match legacy mono RMS for spectral/order deltas
            # and stereo RMS for listening pair level matching.
            spectral_gain = legacy["mono_rms_dbfs"] - info["mono_rms_dbfs"]
            pair_target = min(
                legacy["stereo_rms"],
                legacy["stereo_rms"] * 10 ** (-1 / 20) / max(1e-30, legacy["peak"]),
                info["stereo_rms"] * 10 ** (-1 / 20) / max(1e-30, info["peak"]),
            ) if legacy["peak"] > 0 and info["peak"] > 0 else 0.0
            pair_gains = {
                "legacy": pair_target / max(1e-30, legacy["stereo_rms"]),
                name: pair_target / max(1e-30, info["stereo_rms"]),
            }
            octave_delta = {
                key: info["octave_bands_dbfs"][key] - legacy["octave_bands_dbfs"][key]
                - (info["mono_rms_dbfs"] - legacy["mono_rms_dbfs"])
                for key in legacy["octave_bands_dbfs"]
            }
            scenario_metrics = {}
            if scenario == "v8-limiter":
                var_mono = [(a + b) * 0.5 for a, b in zip(left, right)]
                leg_mono = [(a + b) * 0.5 for a, b in zip(legacy_left, legacy_right)]
                scenario_metrics["limiter_10ms_rms_p95_p5_settled_db"] = \
                    rms_10ms_p95_minus_p5_db(var_mono, rate, 1.5)
                scenario_metrics["legacy_limiter_10ms_rms_p95_p5_settled_db"] = \
                    rms_10ms_p95_minus_p5_db(leg_mono, legacy_rate, 1.5)
            if scenario == "v8-rapid-rev":
                var_mono = [(a + b) * 0.5 for a, b in zip(left, right)]
                leg_mono = [(a + b) * 0.5 for a, b in zip(legacy_left, legacy_right)]
                var_tail = window_rms_db(var_mono, rate, 1.9, 2.6)
                leg_tail = window_rms_db(leg_mono, legacy_rate, 1.9, 2.6)
                if var_tail is not None and leg_tail is not None:
                    scenario_metrics["rapid_rev_tail_after_lift_matched_delta_db"] = \
                        var_tail + spectral_gain - leg_tail
                    scenario_metrics["legacy_rapid_rev_tail_after_lift_dbfs"] = leg_tail
            order_delta = {}
            if args.orders and legacy_orders is not None and legacy_trace.exists():
                mono = [(a + b) * 0.5 for a, b in zip(left, right)]
                orders = engine_orders(legacy_trace, mono, rate, 0.0, len(mono) / rate)
                if orders is not None:
                    for key, value in legacy_orders.get("harmonic_order_dbfs", {}).items():
                        if key in ("0.5", "1.0", "1.5", "2.0", "3.0", "4.0", "6.0", "8.0"):
                            other = orders.get("harmonic_order_dbfs", {}).get(key)
                            if other is not None:
                                delta = other - value + spectral_gain
                                order_delta[key] = delta
            report["variants_metrics"] = report.get("variants_metrics", {})
            entry = {
                "metrics": {k: v for k, v in info.items()
                            if k not in ("stereo_rms", "mono_rms", "peak")},
                "level_match_gain_db_for_spectral": spectral_gain,
                "pair_gain_db": {
                    "legacy": 20 * math.log10(max(1e-30, pair_gains["legacy"])),
                    name: 20 * math.log10(max(1e-30, pair_gains[name])),
                },
                "rms_matched_octave_delta_db": octave_delta,
                "rms_matched_order_delta_db": order_delta,
                "max_abs_octave_delta_db": max(abs(v) for v in octave_delta.values()),
                "crest_delta_db": info["crest_db"] - legacy["crest_db"],
                "scenario_metrics": scenario_metrics,
                "diagnostics": metadata.get(name, {}).get(scenario, {}),
            }
            scenario_report["variants"][name] = entry
            if not args.no_pairs:
                pair_dir = args.output / "listening" / name
                legacy_out = pair_dir / f"{scenario}-A-legacy.wav"
                variant_out = pair_dir / f"{scenario}-B-{name}.wav"
                write_dithered_stereo(legacy_out, legacy_rate, legacy_left,
                                      legacy_right, pair_gains["legacy"])
                write_dithered_stereo(variant_out, rate, left, right,
                                      pair_gains[name])
                report["pairs"].setdefault(name, {})[scenario] = {
                    "legacy": str(legacy_out), "variant": str(variant_out),
                    "pair_gain_db": entry["pair_gain_db"],
                    "rms_matched_octave_delta_db": octave_delta,
                    "unmatched_float": {
                        "legacy": str(float_dir / "legacy" / f"{scenario}.wav"),
                        "variant": str(path),
                    },
                }
            print(f"{scenario:18s} {name:26s} "
                  f"rms={info['stereo_rms_dbfs']:7.2f} peak={info['peak_dbfs']:7.2f} "
                  f"match={spectral_gain:+6.2f}dB "
                  f"maxOct={entry['max_abs_octave_delta_db']:5.2f}dB "
                  f"crestDelta={entry['crest_delta_db']:+5.2f}dB", flush=True)
        report["scenarios"][scenario] = scenario_report
    output_report = args.report or (args.output / "isolation-report.json")
    output_report.parent.mkdir(parents=True, exist_ok=True)
    output_report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"report: {output_report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
