#!/usr/bin/env python3
"""Phase A engine/exhaust audio improvement candidate preparation.

Renders the current default chain and the opt-in Phase A candidates
(`--audio-candidate-resonance`, `--audio-candidate-attack`,
`--audio-candidate-dynamics`) with identical scenarios as stereo 48 kHz
32-bit float WAVs, exports float-domain RMS-matched stereo 16-bit TPDF
listening pairs and common-gain un-matched pairs, verifies the current default
against `tests/audio_baseline_candidate_v1.json`, and reports objective
metrics and diagnostics.

Only the Python standard library is used. Outputs stay in ignored captures/.
"""

import argparse
import array
import concurrent.futures
import hashlib
import json
import math
import pathlib
import struct
import subprocess
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import engine_orders
from audio_isolation import (analyze, parse_diagnostics, read_float_wav,
                             rms_10ms_p95_minus_p5_db, write_dithered_stereo)
from audio_regression import MATRIX, windowed_band_levels

SCENARIOS = {
    **MATRIX,
    "inline6-hold4000": ["--engine", "inline6", "--scenario", "dyno-hold",
                          "--target-rpm", "4000", "--pedal", "0.5", "--seconds", "3.5"],
    "v8-single-hold4000": ["--engine", "v8-single-intake", "--scenario", "dyno-hold",
                            "--target-rpm", "4000", "--pedal", "0.5", "--seconds", "3.5"],
}

VARIANTS = {
    "default": [],
    "resonance": ["--audio-candidate-resonance"],
    "attack": ["--audio-candidate-attack"],
    "dynamics": ["--audio-candidate-dynamics"],
}
CANDIDATES = ["resonance", "attack", "dynamics"]

WINDOWS = {
    "v8-start": [("pre_catch", 0.0, 0.5), ("catch", 0.5, 1.2), ("last_second", 1.4, 2.4)],
    "v8-warm-idle": [("last_second", 5.0, 6.0)],
    "v8-cold-idle": [("last_second", 5.0, 6.0)],
    "v8-hold2500": [("last_second", 2.5, 3.5)],
    "v8-hold4000": [("last_second", 2.5, 3.5)],
    "v8-hold7800": [("last_second", 2.5, 3.5)],
    "v8-limiter": [("last_second", 4.0, 5.0)],
    "v8-shutdown": [("pre_cut", 1.2, 1.5), ("run_down", 1.8, 2.2),
                    ("tail", 2.4, 3.0), ("late", 4.5, 5.0)],
    "v8-rapid-rev": [("gas_on", 1.5, 1.8), ("lift_transition", 1.8, 2.0),
                     ("post_lift", 2.0, 2.5), ("tail", 3.0, 4.0)],
    "v8-full-load": [("last_second", 7.0, 8.0), ("load_hold", 6.0, 7.0)],
    "boxer6-hold4000": [("last_second", 2.5, 3.5)],
    "inline4-hold4000": [("last_second", 2.5, 3.5)],
    "inline6-hold4000": [("last_second", 2.5, 3.5)],
    "v8-single-hold4000": [("last_second", 2.5, 3.5)],
}

LEGACY_BANDS = ("80-250_hz", "250-1000_hz", "1000-4000_hz", "4000-10000_hz")
OCTAVE_KEYS = ("63_hz", "125_hz", "250_hz", "500_hz", "1000_hz",
               "2000_hz", "4000_hz", "8000_hz", "16000_hz")


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest().upper()


def pcm16_wav_sha256(path):
    """Hash the 16-bit PCM WAV the CLI would write for this float render."""
    rate, left, right = read_float_wav(path)
    frames = len(left)
    samples = array.array("h")
    append = samples.append
    for l, r in zip(left, right):
        for value in (l, r):
            clamped = max(-1.0, min(1.0, value))
            # Match C++ float arithmetic in pcm16(): 32767 * clamp(float) is
            # rounded to float32 before std::lround.
            scaled = struct.unpack("<f", struct.pack("<f", 32767.0 * clamped))[0]
            rounded = int(math.floor(scaled + 0.5)) if scaled >= 0.0 else int(math.ceil(scaled - 0.5))
            append(max(-32768, min(32767, rounded)))
    if sys.byteorder != "little":
        samples.byteswap()
    data = samples.tobytes()
    header = b"RIFF" + struct.pack("<I", len(data) + 36) + b"WAVEfmt " + struct.pack(
        "<IHHIIHH", 16, 1, 2, rate, rate * 4, 4, 16) + b"data" + struct.pack("<I", len(data))
    digest = hashlib.sha256()
    digest.update(header)
    digest.update(data)
    return digest.hexdigest().upper(), frames


def narrow_band_dbfs(mono, rate, low_hz, high_hz, max_windows=8):
    from audio_fidelity import narrow_band_dbfs as implementation
    return implementation(mono, rate, low_hz, high_hz, max_windows)


def window_rms_metrics(left, right, rate, begin, end):
    first = max(0, round(begin * rate))
    stop = min(len(left), round(end * rate))
    if stop <= first:
        return None
    l = left[first:stop]
    r = right[first:stop]
    stereo = math.sqrt((sum(v * v for v in l) + sum(v * v for v in r)) / (2 * max(1, len(l))))
    mono = [(a + b) * 0.5 for a, b in zip(l, r)]
    mono_rms = math.sqrt(sum(v * v for v in mono) / max(1, len(mono)))
    return {
        "begin_s": begin,
        "end_s": end,
        "stereo_rms_dbfs": 20.0 * math.log10(max(1e-12, stereo)),
        "mono_rms_dbfs": 20.0 * math.log10(max(1e-12, mono_rms)),
    }


def event_metrics(mono, rate):
    block = max(1, round(rate * 0.01))
    levels = []
    for start in range(0, len(mono) - block + 1, block):
        chunk = mono[start:start + block]
        levels.append(10.0 * math.log10(max(1e-24, sum(v * v for v in chunk) / len(chunk))))
    if not levels:
        return {}
    last_audible = None
    first_audible = None
    for index, level in enumerate(levels):
        if level >= -60.0:
            last_audible = (index + 1) * 0.01
            if first_audible is None:
                first_audible = index * 0.01
    return {
        "first_10ms_above_m60_dbfs_s": first_audible,
        "last_10ms_above_m60_dbfs_s": last_audible,
    }


def render_command(exe, scenario, wav, trace, threads, flags):
    command = [str(exe)] + SCENARIOS[scenario] + [
        "--threads", str(threads), "--rate", "48000",
        "--wav", str(wav), "--wav-f32", "--audio-diagnostics",
    ]
    if trace is not None:
        command += ["--trace", str(trace)]
    return command + flags


def analyze_render(rate, left, right, scenario, trace_path):
    report = analyze(rate, left, right)
    mono = [(a + b) * 0.5 for a, b in zip(left, right)]
    octaves, bands = windowed_band_levels(mono, rate)
    report["octave_bands_dbfs"] = octaves
    report["band_levels_dbfs"] = bands
    report["band_420_445_dbfs"] = narrow_band_dbfs(mono, rate, 420.0, 445.0)
    report["band_1000_4000_dbfs"] = bands.get("1000-4000_hz")
    report["detail_balance_db"] = bands.get("1000-4000_hz", -240.0) - bands.get("250-1000_hz", -240.0)
    windows = {}
    for name, begin, end in WINDOWS.get(scenario, []):
        if begin < report["duration_s"]:
            stop_seconds = min(end, report["duration_s"])
            window = window_rms_metrics(left, right, rate, begin, stop_seconds)
            if window and name in ("last_second", "gas_on", "post_lift", "pre_cut", "run_down"):
                first = max(0, round(begin * rate))
                stop = min(len(mono), round(stop_seconds * rate))
                octave_window, bands_window = windowed_band_levels(mono[first:stop], rate)
                window["octave_bands_dbfs"] = octave_window
                window["band_levels_dbfs"] = bands_window
            windows[name] = window
    report["windows"] = windows
    if scenario in ("v8-start", "v8-shutdown"):
        report["events"] = event_metrics(mono, rate)
    if trace_path is not None and trace_path.exists():
        orders = engine_orders(trace_path, mono, rate, 0.0, len(mono) / rate)
        if orders and orders.get("cycles", 0) > 0:
            harmonic = orders.get("harmonic_order_dbfs", {})
            report["orders"] = {
                "cycles": orders.get("cycles", 0),
                "cycle_rms_cv": orders.get("cycle_rms_cv"),
                "key_orders_dbfs": {key: harmonic[key] for key in
                                    ("0.5", "1.0", "1.5", "2.0", "3.0", "4.0", "6.0", "8.0")
                                    if key in harmonic},
            }
    if scenario == "v8-limiter":
        report["limiter_10ms_rms_p95_p5_settled_db"] = rms_10ms_p95_minus_p5_db(
            mono, rate, 1.5)
    report["finite"] = all(math.isfinite(a) and math.isfinite(b) for a, b in zip(left, right))
    report["dc_offset_left"] = sum(left) / max(1, len(left))
    report["dc_offset_right"] = sum(right) / max(1, len(right))
    return report


def compare_to_default(default_metrics, variant_metrics):
    mono_delta = variant_metrics["mono_rms_dbfs"] - default_metrics["mono_rms_dbfs"]
    octave_delta = {
        key: variant_metrics["octave_bands_dbfs"][key] - default_metrics["octave_bands_dbfs"][key]
             - mono_delta
        for key in OCTAVE_KEYS
    }
    band_delta = {
        key: variant_metrics["band_levels_dbfs"][key] - default_metrics["band_levels_dbfs"][key]
             - mono_delta
        for key in LEGACY_BANDS
    }
    window_delta = {}
    window_band_delta = {}
    window_octave_delta = {}
    for name, window in default_metrics.get("windows", {}).items():
        other = variant_metrics.get("windows", {}).get(name)
        if window and other:
            window_delta[name] = {
                "rms_delta_db": other["stereo_rms_dbfs"] - window["stereo_rms_dbfs"],
                "variant_rms_dbfs": other["stereo_rms_dbfs"],
            }
            if "band_levels_dbfs" in window and "band_levels_dbfs" in other:
                window_mono_delta = other["mono_rms_dbfs"] - window["mono_rms_dbfs"]
                window_band_delta[name] = {
                    key: other["band_levels_dbfs"][key] - window["band_levels_dbfs"][key]
                         - window_mono_delta
                    for key in LEGACY_BANDS
                }
            if "octave_bands_dbfs" in window and "octave_bands_dbfs" in other:
                window_mono_delta = other["mono_rms_dbfs"] - window["mono_rms_dbfs"]
                window_octave_delta[name] = {
                    key: other["octave_bands_dbfs"][key] - window["octave_bands_dbfs"][key]
                         - window_mono_delta
                    for key in OCTAVE_KEYS
                }
    order_delta = {}
    default_orders = default_metrics.get("orders", {}).get("key_orders_dbfs")
    variant_orders = variant_metrics.get("orders", {}).get("key_orders_dbfs")
    if default_orders and variant_orders:
        order_delta = {
            key: variant_orders[key] - default_orders[key] - mono_delta
            for key in default_orders if key in variant_orders
        }
    result = {
        "unmatched_rms_delta_db": variant_metrics["stereo_rms_dbfs"] - default_metrics["stereo_rms_dbfs"],
        "crest_delta_db": variant_metrics["crest_db"] - default_metrics["crest_db"],
        "rms_matched_octave_delta_db": octave_delta,
        "max_abs_rms_matched_octave_delta_db": max(abs(v) for v in octave_delta.values()),
        "rms_matched_band_delta_db": band_delta,
        "band_420_445_matched_delta_db":
            variant_metrics["band_420_445_dbfs"] - default_metrics["band_420_445_dbfs"] - mono_delta,
        "detail_balance_delta_db":
            variant_metrics["detail_balance_db"] - default_metrics["detail_balance_db"],
        "band_1000_4000_matched_delta_db":
            band_delta["1000-4000_hz"],
        "band_4000_10000_matched_delta_db":
            band_delta["4000-10000_hz"],
        "window_delta_vs_default": window_delta,
        "window_band_matched_delta_db": window_band_delta,
        "window_octave_matched_delta_db": window_octave_delta,
        "matched_order_delta_db": order_delta,
        "limiter_delta_db": (
            variant_metrics["limiter_10ms_rms_p95_p5_settled_db"]
            - default_metrics["limiter_10ms_rms_p95_p5_settled_db"]
            if "limiter_10ms_rms_p95_p5_settled_db" in default_metrics
            and "limiter_10ms_rms_p95_p5_settled_db" in variant_metrics else None),
    }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=pathlib.Path)
    parser.add_argument("--output", default=pathlib.Path("captures/audio-astra-prep"), type=pathlib.Path)
    parser.add_argument("--baseline", default=pathlib.Path("tests/audio_baseline_candidate_v1.json"),
                        type=pathlib.Path)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--scenario", action="append")
    parser.add_argument("--reuse", action="store_true")
    parser.add_argument("--skip-unmatched", action="store_true")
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
    tasks = []
    metadata = {}
    metadata_path = output / "metadata.json"
    cached = json.loads(metadata_path.read_text(encoding="utf-8")) if metadata_path.exists() else {}
    for scenario in scenarios:
        for variant, flags in VARIANTS.items():
            wav = float_dir / variant / f"{scenario}.wav"
            trace = trace_dir / f"{scenario}.csv" if variant == "default" else None
            if args.reuse and wav.exists() and (trace is None or trace.exists()):
                metadata.setdefault(variant, {})[scenario] = cached.get(variant, {}).get(scenario, {})
                continue
            wav.parent.mkdir(parents=True, exist_ok=True)
            tasks.append((variant, scenario, wav, trace, flags))

    def run_task(task):
        variant, scenario, wav, trace, flags = task
        command = render_command(exe, scenario, wav, trace, args.threads, flags)
        result = subprocess.run(command, check=True, capture_output=True, text=True)
        diagnostics = parse_diagnostics(result.stdout)
        return variant, scenario, command, diagnostics

    if tasks:
        print(f"rendering {len(tasks)} float runs with {args.jobs} jobs", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for variant, scenario, command, diagnostics in pool.map(run_task, tasks):
                metadata.setdefault(variant, {})[scenario] = {
                    **diagnostics,
                    "command": " ".join(command),
                    "wav_sha256": sha256_file(float_dir / variant / f"{scenario}.wav"),
                }
                print(f"rendered {variant:10s} {scenario:20s} "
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
                "pcm16_sha256": digest,
                "expected_sha256": expected_hash,
                "frames": frames,
                "expected_frames": expected_frames,
                "bit_identical": match,
            }
            if not match:
                issues.append(f"default baseline mismatch for {scenario}")

    # Analyze every render.
    analysis = {}
    for scenario in scenarios:
        analysis[scenario] = {}
        for variant in VARIANTS:
            wav = float_dir / variant / f"{scenario}.wav"
            if not wav.exists():
                continue
            rate, left, right = read_float_wav(wav)
            trace = trace_dir / f"{scenario}.csv" if variant == "default" else trace_dir / f"{scenario}.csv"
            entry = analyze_render(rate, left, right, scenario, trace)
            entry["_rate"] = rate
            entry["_left"] = left
            entry["_right"] = right
            entry["wav_sha256"] = sha256_file(wav)
            entry["diagnostics"] = metadata.get(variant, {}).get(scenario, {})
            if not entry["finite"]:
                issues.append(f"non-finite samples in {variant}/{scenario}")
            if entry["clipped_samples_float"] != 0:
                issues.append(f"clipped float samples in {variant}/{scenario}")
            if entry["peak_dbfs"] >= -0.02:
                issues.append(f"peak too close to full scale in {variant}/{scenario}")
            analysis[scenario][variant] = entry

    # Listening and common-gain un-matched exports.
    global_peak = 0.0
    for scenario in scenarios:
        for variant in VARIANTS:
            if variant in analysis[scenario]:
                global_peak = max(global_peak, analysis[scenario][variant]["peak"])
    global_gain = (10.0 ** (-1.0 / 20.0)) / global_peak if global_peak > 0 else 0.0
    global_gain_db = 20.0 * math.log10(max(1e-30, global_gain))
    pair_report = {}
    for scenario in scenarios:
        if "default" not in analysis[scenario]:
            continue
        standard = analysis[scenario]["default"]
        for candidate in CANDIDATES:
            if candidate not in analysis[scenario]:
                continue
            variant = analysis[scenario][candidate]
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
            write_dithered_stereo(a_path, standard["_rate"], standard["_left"], standard["_right"], gain_default)
            write_dithered_stereo(b_path, variant["_rate"], variant["_left"], variant["_right"], gain_variant)
            entry = {
                "a": str(a_path), "b": str(b_path),
                "pair_rms_dbfs": 20.0 * math.log10(max(1e-30, target)),
                "gain_a_db": 20.0 * math.log10(max(1e-30, gain_default)),
                "gain_b_db": 20.0 * math.log10(max(1e-30, gain_variant)),
            }
            if not args.skip_unmatched:
                unmatched_dir = output / "unmatched16" / candidate
                ua = unmatched_dir / f"{scenario}-A-default.wav"
                ub = unmatched_dir / f"{scenario}-B-{candidate}.wav"
                write_dithered_stereo(ua, standard["_rate"], standard["_left"], standard["_right"], global_gain)
                write_dithered_stereo(ub, variant["_rate"], variant["_left"], variant["_right"], global_gain)
                entry["unmatched_a"] = str(ua)
                entry["unmatched_b"] = str(ub)
            pair_report.setdefault(candidate, {})[scenario] = entry

    # Comparisons and derived balances.
    results = {}
    derived = {}
    for scenario in scenarios:
        entry = {"default": analysis[scenario]["default"], "candidates": {}}
        for candidate in CANDIDATES:
            if candidate not in analysis[scenario]:
                continue
            variant_copy = {k: v for k, v in analysis[scenario][candidate].items()
                            if not k.startswith("_")}
            entry["candidates"][candidate] = {
                "metrics": variant_copy,
                "comparison": compare_to_default(analysis[scenario]["default"],
                                                 analysis[scenario][candidate]),
            }
        default_copy = {k: v for k, v in analysis[scenario]["default"].items() if not k.startswith("_")}
        entry["default"] = default_copy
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
        "scenarios": scenarios,
        "threads": args.threads,
        "unmatched_common_gain_db": global_gain_db,
        "baseline_check": baseline_check,
        "issues": issues,
        "derived": derived,
        "pairs": pair_report,
        "results": results,
    }
    (output / "phase-a-report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    # Compact CSV and Markdown summary.
    rows = []
    for scenario in scenarios:
        if scenario not in results or "default" not in results[scenario]:
            continue
        base = results[scenario]["default"]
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
            rows.append({
                "scenario": scenario,
                "candidate": candidate,
                "rms_dbfs": round(m["stereo_rms_dbfs"], 3),
                "peak_dbfs": round(m["peak_dbfs"], 3),
                "crest_db": round(m["crest_db"], 3),
                "d_rms_db": round(c["unmatched_rms_delta_db"], 3),
                "d_crest_db": round(c["crest_delta_db"], 3),
                "max_oct_matched_db": round(c["max_abs_rms_matched_octave_delta_db"], 3),
                "d_430_matched_db": round(c["band_420_445_matched_delta_db"], 3),
                "d_500_oct_matched_db": round(c["rms_matched_octave_delta_db"]["500_hz"], 3),
                "d_1k4k_matched_db": round(c["band_1000_4000_matched_delta_db"], 3),
                "d_4k10k_matched_db": round(c["band_4000_10000_matched_delta_db"], 3),
                "d_detail_balance_db": round(c["detail_balance_delta_db"], 3),
                "steady_window": steady_window or "",
                "steady_1k4k_matched_db": (round(steady_band.get("1000-4000_hz", 0.0), 3)
                                           if steady_band else ""),
                "steady_4k10k_matched_db": (round(steady_band.get("4000-10000_hz", 0.0), 3)
                                            if steady_band else ""),
                "steady_max_oct_matched_db": (round(max(abs(v) for v in steady_oct.values()), 3)
                                              if steady_oct else ""),
                "limiter_p95_p5_db": (round(m["limiter_10ms_rms_p95_p5_settled_db"], 3)
                                      if "limiter_10ms_rms_p95_p5_settled_db" in m else ""),
                "clipped": m["clipped_samples_float"],
                "finite": int(m["finite"]),
            })
    if rows:
        import csv
        with open(output / "phase-a-summary.csv", "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    lines = ["# Phase A objective summary", ""]
    lines.append(f"- Baseline check: {sum(1 for v in baseline_check.values() if v['bit_identical'])}/"
                 f"{len(baseline_check)} classical default PCM16 hashes bit-identical")
    lines.append(f"- Issues: {len(issues)}" + (": " + "; ".join(issues) if issues else ""))
    lines.append(f"- Common un-matched gain: {global_gain_db:+.2f} dB")
    lines.append("")
    lines.append("| Scenario | Candidate | dRMS dB | Crest Δ dB | 430 Δ dB | Whole 1–4k Δ dB | Steady 1–4k Δ dB | Steady 4–10k Δ dB | Steady max oct Δ dB | Limiter P95–P5 dB | Peak dBFS |")
    lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for row in rows:
        def fmt(value):
            return f"{value:+.2f}" if value != "" else "-"
        lines.append(f"| {row['scenario']} | {row['candidate']} | {row['d_rms_db']:+.2f} | "
                     f"{row['d_crest_db']:+.2f} | {row['d_430_matched_db']:+.2f} | "
                     f"{row['d_1k4k_matched_db']:+.2f} | {fmt(row['steady_1k4k_matched_db'])} | "
                     f"{fmt(row['steady_4k10k_matched_db'])} | "
                     f"{row['steady_max_oct_matched_db'] if row['steady_max_oct_matched_db'] != '' else '-'} | "
                     f"{row['limiter_p95_p5_db'] if row['limiter_p95_p5_db'] != '' else '-'} | "
                     f"{row['peak_dbfs']:.2f} |")
    lines.append("")
    lines.append("## Derived dynamics (RMS dB, un-matched common reference)")
    lines.append("")
    for variant in VARIANTS:
        item = derived.get(variant, {})
        lines.append(f"- **{variant}**: " + ", ".join(f"{k}={v:+.2f}" for k, v in item.items()))
    lines.append("")
    (output / "phase-a-summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"issues={issues}", flush=True)
    print(f"report: {output / 'phase-a-report.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
