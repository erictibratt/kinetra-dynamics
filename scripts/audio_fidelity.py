#!/usr/bin/env python3
"""Render and compare audio fidelity experiments against the current new standard.

The baseline is always the current application standard (the conservative
legacy-anchored preset, `--audio-candidate`), never the historical legacy chain.
All CLI renders are stereo 32-bit float WAVs. For every variant the script writes:

* exact un-matched float renders under `float/<variant>/<scenario>.wav`;
* float-domain stereo level-matched 16-bit TPDF-dithered listening pairs under
  `listening/<variant>/<scenario>-A-standard.wav` / `-B-<variant>.wav`;
* common-gain un-matched stereo 16-bit files under
  `unmatched16/<variant>/<scenario>-A-standard.wav` / `-B-<variant>.wav` using ONE global gain for the whole
  matrix so dynamics can be compared by listening without per-scenario matching;
* a JSON report with RMS, crest, peak margin, short-term K-weighted loudness
  windows, load-step/lift balance, limiter envelope and matched octave deltas.

Only the Python standard library is used. Outputs stay in ignored captures/.
"""

import argparse
import concurrent.futures
import json
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import fft
from audio_isolation import (analyze, parse_diagnostics, percentile, read_float_wav,
                             rms_10ms_p95_minus_p5_db, render_one, write_dithered_stereo)
from audio_regression import MATRIX, OCTAVE_CENTERS

STAGES = {
    "dynamics": {
        "standard": ["--audio-candidate"],
        "dyn-75": ["--audio-candidate", "--agc-correction", "0.75"],
        "dyn-50": ["--audio-candidate", "--agc-correction", "0.5"],
        "dyn-25": ["--audio-candidate", "--agc-correction", "0.25"],
    },
    "resonance": {
        "standard": ["--audio-candidate"],
        "modal430-gain-m1p5": ["--audio-candidate", "--modal-430-gain-db", "-1.5"],
        "modal430-gain-m3": ["--audio-candidate", "--modal-430-gain-db", "-3"],
        "modal430-q85": ["--audio-candidate", "--modal-430-q-scale", "0.85"],
        "modal430-q75": ["--audio-candidate", "--modal-430-q-scale", "0.75"],
        "modal430-gain-m3-q75": ["--audio-candidate", "--modal-430-gain-db", "-3",
                                  "--modal-430-q-scale", "0.75"],
    },
    "layers": {
        "standard": ["--audio-candidate"],
        "mech-p3": ["--audio-candidate", "--mechanical-db", "3"],
        "mech-p6": ["--audio-candidate", "--mechanical-db", "6"],
        "mech-intake-loadmix": ["--audio-candidate", "--mechanical-db", "3",
                                "--intake-layer-db", "3",
                                "--intake-load-mix", "on",
                                "--mechanical-load-mix", "on"],
        "intake-loadmix": ["--audio-candidate", "--intake-load-mix", "on"],
        "mech-loadmix": ["--audio-candidate", "--mechanical-load-mix", "on"],
    },
    "events": {
        "standard": ["--audio-candidate"],
        "shutdown-tail": ["--audio-candidate", "--shutdown-tail"],
    },
}


def combined(stages):
    variants = {}
    for stage in stages:
        for name, args in STAGES[stage].items():
            if name == "standard":
                variants.setdefault(name, args)
            else:
                variants.setdefault(name, args)
    # Put standard first while preserving deterministic order.
    if "standard" in variants:
        standard = variants.pop("standard")
        variants = {"standard": standard, **variants}
    return variants


def k_weight(values, rate):
    """ITU-R BS.1770 K-weighting for a 48 kHz signal."""
    if rate != 48000:
        raise ValueError("loudness window measurement expects 48 kHz audio")
    stages = (
        ((1.53512485958697, -2.69169618940638, 1.19839281085285),
         (1.0, -1.69065929318241, 0.73248077421585)),
        ((1.0, -2.0, 1.0),
         (1.0, -1.99004745483398, 0.99007225036621)),
    )
    signal = values
    for (b0, b1, b2), (_, a1, a2) in stages:
        x1 = x2 = y1 = y2 = 0.0
        output = [0.0] * len(signal)
        for i, x in enumerate(signal):
            y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            x2, x1 = x1, x
            y2, y1 = y1, y
            output[i] = y
        signal = output
    return signal


def window_rms(values):
    if not values:
        return None
    return 20.0 * math.log10(max(1e-12, math.sqrt(sum(v * v for v in values) / len(values))))


def window_lufs(left, right, rate, begin, end):
    """Ungated short-term K-weighted loudness over [begin, end] seconds."""
    first = max(0, round(begin * rate))
    stop = min(len(left), round(end * rate))
    if stop <= first:
        return None
    pre = max(0, first - round(0.1 * rate))
    lk = k_weight(left[pre:stop], rate)[first - pre:]
    rk = k_weight(right[pre:stop], rate)[first - pre:]
    power = (sum(v * v for v in lk) + sum(v * v for v in rk)) / max(1, len(lk))
    return -0.691 + 10.0 * math.log10(max(1e-12, power))


def window_metrics(left, right, rate, begin, end):
    first = max(0, round(begin * rate))
    stop = min(len(left), round(end * rate))
    if stop <= first:
        return None
    mono = [(a + b) * 0.5 for a, b in zip(left[first:stop], right[first:stop])]
    stereo_rms = math.sqrt((sum(v * v for v in left[first:stop])
                            + sum(v * v for v in right[first:stop]))
                           / (2 * max(1, stop - first)))
    return {
        "begin_s": begin,
        "end_s": end,
        "stereo_rms_dbfs": 20.0 * math.log10(max(1e-12, stereo_rms)),
        "mono_rms_dbfs": window_rms(mono),
        "lufs": window_lufs(left, right, rate, begin, end),
    }


WINDOWS = {
    "v8-start": [("last_second", 1.4, 2.4)],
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
}


def narrow_band_dbfs(mono, rate, low_hz, high_hz, max_windows=8):
    """Hann-windowed average power in [low_hz, high_hz) in dBFS."""
    n = 2048 if len(mono) >= 2048 else 1 << max(1, (len(mono) - 1).bit_length())
    if n < 16:
        return -240.0
    window = [0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1)) for i in range(n)]
    mean_square_window = sum(w * w for w in window) / n
    starts = max(1, min(max_windows, (len(mono) - n) // max(1, n // 2) + 1))
    stride = max(1, (len(mono) - n) // max(1, starts - 1)) if starts > 1 else 1
    bin_hz = rate / n
    scale = 2.0 / (n * n * mean_square_window)
    power = 0.0
    count = 0
    for start in range(0, len(mono) - n + 1, stride):
        transformed = fft([mono[start + i] * window[i] for i in range(n)])
        for k in range(1, n // 2):
            frequency = k * bin_hz
            if low_hz <= frequency < high_hz:
                power += (transformed[k].real ** 2 + transformed[k].imag ** 2) * scale
        count += 1
        if count >= starts:
            break
    return 10.0 * math.log10(max(1e-20, power / max(1, count)))


def analyze_variant(rate, left, right, scenario):
    base = analyze(rate, left, right)
    duration = base["duration_s"]
    mono = [(a + b) * 0.5 for a, b in zip(left, right)]
    windows = {}
    for name, begin, end in WINDOWS.get(scenario, []):
        if begin < duration:
            windows[name] = window_metrics(left, right, rate, begin, min(end, duration))
    return {
        "metrics": {k: v for k, v in base.items()
                    if k not in ("octave_bands_dbfs", "transient", "stereo",
                                 "stereo_rms", "mono_rms", "peak")},
        "octave_bands_dbfs": base["octave_bands_dbfs"],
        "band_420_445_dbfs": narrow_band_dbfs(mono, rate, 420.0, 445.0),
        "transient": base["transient"],
        "windows": windows,
        "stereo": base["stereo"],
        "peak_margin_dbfs": -base["peak_dbfs"],
        "stereo_rms": base["stereo_rms"],
        "peak": base["peak"],
    }


def render_command(exe, scenario, wav, trace, threads, flags):
    cmd = [str(exe)] + MATRIX[scenario] + [
        "--threads", str(threads), "--rate", "48000",
        "--wav", str(wav), "--wav-f32", "--audio-diagnostics",
    ]
    if trace is not None:
        cmd += ["--trace", str(trace)]
    return cmd + flags


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--stage", action="append",
                        choices=["dynamics", "resonance", "layers", "events", "all"],
                        help="experiment stage (repeatable; default dynamics)")
    parser.add_argument("--variants-file", type=pathlib.Path,
                        help="JSON object mapping variant name to CLI argument list")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--scenario", action="append", choices=sorted(MATRIX))
    parser.add_argument("--no-pairs", action="store_true")
    parser.add_argument("--no-unmatched", action="store_true")
    parser.add_argument("--report", type=pathlib.Path)
    parser.add_argument("--reuse", action="store_true",
                        help="Reuse existing float renders when present")
    args = parser.parse_args()

    if args.variants_file:
        variants = json.loads(args.variants_file.read_text(encoding="utf-8"))
        if "standard" not in variants:
            variants = {"standard": ["--audio-candidate"], **variants}
        stages = ["custom"]
    else:
        selected = args.stage or ["dynamics"]
        if "all" in selected:
            selected = list(STAGES)
        variants = combined(selected)
        stages = selected
    if "standard" not in variants:
        raise SystemExit("variants must include the current standard baseline")
    scenarios = args.scenario or list(MATRIX)
    exe = args.exe.resolve()
    output = args.output
    float_dir = output / "float"
    trace_dir = output / "traces"
    output.mkdir(parents=True, exist_ok=True)
    (float_dir / "standard").mkdir(parents=True, exist_ok=True)
    trace_dir.mkdir(parents=True, exist_ok=True)

    metadata = {}
    tasks = []
    for scenario in scenarios:
        standard_wav = float_dir / "standard" / f"{scenario}.wav"
        standard_trace = trace_dir / f"{scenario}.csv"
        if not (args.reuse and standard_wav.exists()):
            tasks.append(("standard", scenario, standard_wav, standard_trace))
        for name, flags in variants.items():
            if name == "standard":
                continue
            wav = float_dir / name / f"{scenario}.wav"
            wav.parent.mkdir(parents=True, exist_ok=True)
            if not (args.reuse and wav.exists()):
                tasks.append((name, scenario, wav, None))

    def run_task(task):
        name, scenario, wav, trace = task
        cmd = render_command(exe, scenario, wav, trace, args.threads, variants[name])
        info = render_one(cmd)
        return name, scenario, info

    if tasks:
        print(f"rendering {len(tasks)} float runs with {args.jobs} jobs", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for name, scenario, info in pool.map(run_task, tasks):
                metadata.setdefault(name, {})[scenario] = info
                print(f"rendered {name} {scenario} audio_s={info.get('audio_s')} "
                      f"wall_s={info.get('wall_s')}", flush=True)
    cache_path = output / "metadata.json"
    cached = json.loads(cache_path.read_text(encoding="utf-8")) if cache_path.exists() else {}
    for name in variants:
        for scenario in scenarios:
            metadata.setdefault(name, {}).setdefault(scenario, {})
            if not metadata[name][scenario] and cached.get(name, {}).get(scenario):
                metadata[name][scenario] = cached[name][scenario]
    cache_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")

    # First pass: analyze everything and determine one global common gain across
    # the whole selected matrix for the un-matched 16-bit listening renders.
    analyzed = {}
    global_peak = 0.0
    for scenario in scenarios:
        analyzed[scenario] = {}
        for name in variants:
            path = float_dir / name / f"{scenario}.wav"
            if not path.exists():
                continue
            rate, left, right = read_float_wav(path)
            entry = analyze_variant(rate, left, right, scenario)
            entry["_rate"] = rate
            entry["_left"] = left
            entry["_right"] = right
            analyzed[scenario][name] = entry
            global_peak = max(global_peak, entry["peak"])
    global_gain = (10.0 ** (-1.0 / 20.0)) / global_peak if global_peak > 0 else 0.0
    global_gain_db = 20.0 * math.log10(max(1e-30, global_gain))

    report = {
        "baseline": "current new standard (--audio-candidate / audioDefaultOptions)",
        "stages": stages,
        "variants": variants,
        "scenarios": scenarios,
        "unmatched_common_gain_db": global_gain_db,
        "unmatched_common_gain": global_gain,
        "results": {},
        "pairs": {},
        "derived": {},
    }
    for scenario in scenarios:
        if "standard" not in analyzed[scenario]:
            continue
        standard = analyzed[scenario]["standard"]
        scenario_report = {"standard": {
            "metrics": standard["metrics"],
            "octave_bands_dbfs": standard["octave_bands_dbfs"],
            "band_420_445_dbfs": standard["band_420_445_dbfs"],
            "windows": standard["windows"],
            "stereo": standard["stereo"],
            "peak_margin_dbfs": standard["peak_margin_dbfs"],
            "diagnostics": metadata.get("standard", {}).get(scenario, {}),
        }, "variants": {}}
        for name in variants:
            if name == "standard" or name not in analyzed[scenario]:
                continue
            entry = analyzed[scenario][name]
            # Matched spectral deltas: scale variant mono RMS to standard mono RMS.
            spectral_gain = standard["metrics"]["mono_rms_dbfs"] - entry["metrics"]["mono_rms_dbfs"]
            octave_delta = {
                key: entry["octave_bands_dbfs"][key] - standard["octave_bands_dbfs"][key]
                - (entry["metrics"]["mono_rms_dbfs"] - standard["metrics"]["mono_rms_dbfs"])
                for key in standard["octave_bands_dbfs"]
            }
            # Float-domain stereo RMS matching before 16-bit quantisation.
            pair_target = min(
                standard["stereo_rms"],
                standard["stereo_rms"] * 10.0 ** (-1.0 / 20.0) / max(1e-30, standard["peak"]),
                entry["stereo_rms"] * 10.0 ** (-1.0 / 20.0) / max(1e-30, entry["peak"]),
            ) if standard["peak"] > 0 and entry["peak"] > 0 else 0.0
            pair_gains = {
                "standard": pair_target / max(1e-30, standard["stereo_rms"]),
                name: pair_target / max(1e-30, entry["stereo_rms"]),
            }
            window_delta = {}
            for key, window in standard["windows"].items():
                if key in entry["windows"] and window and entry["windows"][key]:
                    window_delta[key] = {
                        "rms_delta_db": entry["windows"][key]["stereo_rms_dbfs"]
                                         - window["stereo_rms_dbfs"],
                        "lufs_delta_db": entry["windows"][key]["lufs"] - window["lufs"],
                        "variant_rms_dbfs": entry["windows"][key]["stereo_rms_dbfs"],
                        "variant_lufs": entry["windows"][key]["lufs"],
                    }
            limiter_metric = None
            if scenario == "v8-limiter":
                limiter_metric = rms_10ms_p95_minus_p5_db(
                    [(a + b) * 0.5 for a, b in zip(entry["_left"], entry["_right"])],
                    entry["_rate"], 1.5)
            variant_report = {
                "metrics": entry["metrics"],
                "octave_bands_dbfs": entry["octave_bands_dbfs"],
                "band_420_445_dbfs": entry["band_420_445_dbfs"],
                "band_420_445_matched_delta_db":
                    entry["band_420_445_dbfs"] - standard["band_420_445_dbfs"]
                    - (entry["metrics"]["mono_rms_dbfs"] - standard["metrics"]["mono_rms_dbfs"]),
                "windows": entry["windows"],
                "stereo": entry["stereo"],
                "peak_margin_dbfs": entry["peak_margin_dbfs"],
                "unmatched_rms_delta_vs_standard_db":
                    entry["metrics"]["stereo_rms_dbfs"] - standard["metrics"]["stereo_rms_dbfs"],
                "crest_delta_vs_standard_db":
                    entry["metrics"]["crest_db"] - standard["metrics"]["crest_db"],
                "window_delta_vs_standard": window_delta,
                "rms_matched_octave_delta_db": octave_delta,
                "max_abs_rms_matched_octave_delta_db": max(abs(v) for v in octave_delta.values()),
                "pair_gain_db": {
                    "standard": 20.0 * math.log10(max(1e-30, pair_gains["standard"])),
                    name: 20.0 * math.log10(max(1e-30, pair_gains[name])),
                },
                "limiter_10ms_rms_p95_p5_settled_db": limiter_metric,
                "diagnostics": metadata.get(name, {}).get(scenario, {}),
            }
            if not args.no_pairs:
                pair_dir = output / "listening" / name
                standard_out = pair_dir / f"{scenario}-A-standard.wav"
                variant_out = pair_dir / f"{scenario}-B-{name}.wav"
                write_dithered_stereo(standard_out, standard["_rate"], standard["_left"],
                                      standard["_right"], pair_gains["standard"])
                write_dithered_stereo(variant_out, entry["_rate"], entry["_left"],
                                      entry["_right"], pair_gains[name])
                report["pairs"].setdefault(name, {})[scenario] = {
                    "standard": str(standard_out),
                    "variant": str(variant_out),
                    "pair_gain_db": variant_report["pair_gain_db"],
                    "unmatched_float": {
                        "standard": str(float_dir / "standard" / f"{scenario}.wav"),
                        "variant": str(float_dir / name / f"{scenario}.wav"),
                    },
                }
            if not args.no_unmatched:
                unmatched_dir = output / "unmatched16" / name
                standard_unmatched = unmatched_dir / f"{scenario}-A-standard.wav"
                variant_unmatched = unmatched_dir / f"{scenario}-B-{name}.wav"
                write_dithered_stereo(standard_unmatched, standard["_rate"], standard["_left"],
                                      standard["_right"], global_gain)
                write_dithered_stereo(variant_unmatched, entry["_rate"], entry["_left"],
                                      entry["_right"], global_gain)
                variant_report["unmatched_common_gain_db"] = global_gain_db
            scenario_report["variants"][name] = variant_report
            print(f"{scenario:18s} {name:24s} "
                  f"rms={entry['metrics']['stereo_rms_dbfs']:7.2f} "
                  f"peak={entry['metrics']['peak_dbfs']:7.2f} "
                  f"crest={entry['metrics']['crest_db']:5.2f} "
                  f"dRMS={variant_report['unmatched_rms_delta_vs_standard_db']:+6.2f}dB "
                  f"last1s={entry['windows'].get('last_second', {}).get('stereo_rms_dbfs', float('nan')):7.2f}",
                  flush=True)
        report["results"][scenario] = scenario_report

    # Derived dynamics balances per variant from un-matched (common gain) windows.
    def window_of(name, scenario, key):
        entry = report["results"].get(scenario, {}).get("variants", {}).get(name)
        if entry is None:
            entry = report["results"].get(scenario, {}).get("standard")
        if not entry:
            return None
        return entry.get("windows", {}).get(key)

    for name in variants:
        derived = {}
        full = window_of(name, "v8-full-load", "last_second")
        idle = window_of(name, "v8-warm-idle", "last_second")
        if full and idle:
            derived["full_load_vs_warm_idle_rms_db"] = (
                full["stereo_rms_dbfs"] - idle["stereo_rms_dbfs"])
            derived["full_load_vs_warm_idle_lufs_db"] = full["lufs"] - idle["lufs"]
        gas_on = window_of(name, "v8-rapid-rev", "gas_on")
        post_lift = window_of(name, "v8-rapid-rev", "post_lift")
        tail = window_of(name, "v8-rapid-rev", "tail")
        if gas_on and post_lift:
            derived["rapid_rev_gas_on_vs_post_lift_rms_db"] = (
                gas_on["stereo_rms_dbfs"] - post_lift["stereo_rms_dbfs"])
        if gas_on and tail:
            derived["rapid_rev_gas_on_vs_tail_rms_db"] = (
                gas_on["stereo_rms_dbfs"] - tail["stereo_rms_dbfs"])
        report["derived"][name] = derived

    output_report = args.report or (output / "fidelity-report.json")
    output_report.parent.mkdir(parents=True, exist_ok=True)
    output_report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"report: {output_report}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
