#!/usr/bin/env python3
"""Deterministic diagnostics for the audio fidelity phase-2 experiments.

Modes:
  sweep   Render a ~30 s 1000->8000 RPM V8 sweep with stage/layer exports
          (`--stem-dir`), resonance transfer analysis, order tracking,
          CSV/JSON/SVG outputs.
  layers  Export individual layers and measure mechanical/intake/valve-seat
          contributions before and after mastering for selected scenarios.
  events  Measure startup gate/catch timing, shutdown tail envelope and
          limiter modulation against engine trace events.

Only the Python standard library is used. Outputs stay in ignored captures/.
"""

import argparse
import bisect
import concurrent.futures
import csv
import html
import json
import math
import pathlib
import subprocess
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import fft
from audio_isolation import (analyze, band_levels, parse_diagnostics, read_float_wav,
                             render_one)
from audio_regression import MATRIX, OCTAVE_CENTERS

SWEEP_ARGS = ["--engine", "v8", "--scenario", "sweep-8000", "--seconds", "32"]


def db(value):
    return 20.0 * math.log10(max(1e-12, abs(value)))


def rms_db(values):
    if not values:
        return -240.0
    return 10.0 * math.log10(max(1e-24, sum(v * v for v in values) / len(values)))


def window_values(values, rate, begin, end):
    first = max(0, round(begin * rate))
    stop = min(len(values), round(end * rate))
    return values[first:stop]


def envelope_db(mono, rate, block_seconds=0.01):
    block = max(1, round(rate * block_seconds))
    levels = []
    for start in range(0, len(mono) - block + 1, block):
        levels.append(rms_db(mono[start:start + block]))
    return levels


def read_trace_times_rpm(path):
    times, rpms = [], []
    with open(path, newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            times.append(float(row["time_s"]))
            rpms.append(float(row["rpm"]))
    return times, rpms


def trace_value(times, values, time):
    index = bisect.bisect_left(times, time)
    if index <= 0:
        return values[0]
    if index >= len(times):
        return values[-1]
    t0, t1 = times[index - 1], times[index]
    fraction = (time - t0) / max(1e-30, t1 - t0)
    return values[index - 1] + fraction * (values[index] - values[index - 1])


def mono_of(left, right):
    return [(a + b) * 0.5 for a, b in zip(left, right)]


def spectrum_power(mono, n, rate):
    window = [0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1)) for i in range(n)]
    mean_square_window = sum(w * w for w in window) / n
    transformed = fft([mono[i] * window[i] for i in range(n)])
    scale = 2.0 / (n * n * mean_square_window)
    return [(transformed[k].real ** 2 + transformed[k].imag ** 2) * scale
            for k in range(1, n // 2)], rate / n


def write_sweep_svg(path, rows, transfer):
    width, height = 1100, 760
    elements = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
                f'viewBox="0 0 {width} {height}">',
                '<rect width="1100" height="760" fill="#101722"/>',
                '<style>text{font-family:Segoe UI,Arial;fill:#dfe8f1;font-size:13px}'
                '.axis{stroke:#40546a}</style>',
                '<text x="44" y="40" style="font-size:21px">V8 1000-8000 RPM sweep: '
                'top-bin frequency and 430 Hz energy share</text>']
    x0, y0, w, h = 70, 70, 960, 260
    elements.append(f'<path class="axis" d="M{x0} {y0}h{w}M{x0} {y0}v{h}"/>')
    duration = max(1e-6, rows[-1]["time_s"] if rows else 1.0)
    for i in range(5):
        x = x0 + w * i / 4
        elements.append(f'<text x="{x:.1f}" y="{y0+h+20}" text-anchor="middle">'
                        f'{duration*i/4:.1f} s</text>')
    points = []
    for row in rows:
        x = x0 + w * row["time_s"] / duration
        freq = max(0.0, min(2000.0, row["top_frequency_hz"]))
        y = y0 + h - h * freq / 2000.0
        points.append(f"{x:.2f},{y:.2f}")
        fraction = max(0.0, min(1.0, row["band_420_440_fraction"]))
        size = 2.0 + 7.0 * fraction
        colour = f"rgb({int(60+195*fraction)},{int(190-100*fraction)},{int(220-160*fraction)})"
        elements.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{size:.1f}" fill="{colour}"/>')
    if points:
        elements.append(f'<polyline points="{" ".join(points)}" fill="none" '
                        f'stroke="#6f8fa8" stroke-width="0.8"/>')
    for f in (0, 430, 1000, 2000):
        y = y0 + h - h * f / 2000.0
        elements.append(f'<text x="{x0-8}" y="{y+4:.1f}" text-anchor="end">{f} Hz</text>')
    elements.append('<text x="70" y="370">Dot size/colour = 420-440 Hz energy fraction; '
                    'height = strongest FFT bin frequency</text>')
    # Transfer curve post-IR / pre-IR magnitude.
    tx0, ty0, tw, th = 70, 410, 960, 280
    elements.append(f'<path class="axis" d="M{tx0} {ty0}h{tw}M{tx0} {ty0}v{th}"/>')
    if transfer:
        finite = [item["gain_db"] for item in transfer["bins"] if item["gain_db"] is not None]
        lo = min(finite) if finite else -40.0
        hi = max(finite) if finite else 20.0
        lo, hi = min(lo, -6.0), max(hi, 6.0)
        curve = []
        for item in transfer["bins"]:
            if item["gain_db"] is None:
                continue
            x = tx0 + tw * (item["hz"] - 20.0) / (1500.0 - 20.0)
            y = ty0 + th - th * (item["gain_db"] - lo) / (hi - lo)
            if 20.0 <= item["hz"] <= 1500.0:
                curve.append(f"{x:.2f},{y:.2f}")
        if curve:
            elements.append(f'<polyline points="{" ".join(curve)}" fill="none" '
                            f'stroke="#68e7d2" stroke-width="1.8"/>')
        elements.append(f'<text x="70" y="410" style="font-size:15px">Post-IR / Pre-IR '
                        f'power response ({lo:.1f} to {hi:.1f} dB)</text>')
        for hz in (100, 250, 430, 700, 1000, 1500):
            x = tx0 + tw * (hz - 20.0) / (1500.0 - 20.0)
            elements.append(f'<text x="{x:.1f}" y="{ty0+th+20}" text-anchor="middle">{hz} Hz</text>')
    elements.append("</svg>")
    path.write_text("\n".join(elements), encoding="utf-8")


def render(exe, args, wav, trace=None, threads=4, extra=""):
    cmd = [str(exe.resolve())] + args + ["--threads", str(threads), "--rate", "48000",
                                         "--wav", str(wav), "--wav-f32", "--audio-diagnostics"]
    if trace is not None:
        cmd += ["--trace", str(trace)]
    if extra:
        cmd += extra.split()
    result = subprocess.run(cmd, check=True, capture_output=True, text=True)
    return parse_diagnostics(result.stdout), " ".join(cmd)


def run_sweep(exe, output, threads, reuse, audio_args=None):
    directory = output / "sweep"
    directory.mkdir(parents=True, exist_ok=True)
    wav = directory / "final.wav"
    stems_dir = directory / "stems"
    trace = directory / "sweep.csv"
    metadata = {}
    flags = list(audio_args) if audio_args else ["--audio-candidate"]
    if not (reuse and wav.exists() and trace.exists() and (stems_dir / "raw-exhaust.wav").exists()):
        cmd = [str(exe.resolve())] + SWEEP_ARGS + [
            "--threads", str(threads), "--rate", "48000", "--audio",
            "--wav", str(wav), "--wav-f32", "--stem-dir", str(stems_dir), "--trace", str(trace),
            "--audio-diagnostics",
        ] + flags
        result = subprocess.run(cmd, check=True, capture_output=True, text=True)
        (directory / "render.log").write_text(" ".join(cmd) + "\n" + result.stdout, encoding="utf-8")
        metadata = parse_diagnostics(result.stdout)
    rate, final_l, final_r = read_float_wav(wav)
    stems = {}
    stem_stats = {}
    for name in ("raw-exhaust", "pre-ir", "post-ir", "post-mastering", "base-mix", "final-mix"):
        sr, left, right = read_float_wav(stems_dir / f"{name}.wav")
        if sr != rate:
            raise ValueError("stem sample-rate mismatch")
        mono = mono_of(left, right)
        stems[name] = mono
        stem_stats[name] = {
            "stereo_rms_dbfs": db(math.sqrt((sum(v * v for v in left)
                                             + sum(v * v for v in right))
                                            / (2 * len(left)))),
            "mono_rms_dbfs": rms_db(mono),
            "peak_dbfs": db(max(max(map(abs, left)), max(map(abs, right)))),
            "frames": len(mono),
        }
    times, rpms = read_trace_times_rpm(trace)
    duration = len(final_l) / rate
    n = 8192
    stride = max(n, round(0.5 * rate))
    final_mono = stems["final-mix"]
    pre_mono = stems["pre-ir"]
    post_mono = stems["post-ir"]
    bin_pre = [0.0] * (n // 2 - 1)
    bin_post = [0.0] * (n // 2 - 1)
    blocks = 0
    rows = []
    for start in range(0, len(final_mono) - n + 1, stride):
        t_center = (start + n / 2) / rate
        rpm = trace_value(times, rpms, t_center)
        power, bin_hz = spectrum_power(final_mono[start:start + n], n, rate)
        total = max(1e-24, sum(power))
        peak_index = max(range(len(power)), key=lambda i: power[i])
        peak_freq = (peak_index + 1) * bin_hz
        near = sum(power[i] for i in range(len(power))
                   if abs((i + 1) * bin_hz - peak_freq) <= 2.0)
        band_430 = sum(power[i] for i in range(len(power))
                       if 420.0 <= (i + 1) * bin_hz <= 440.0)
        low_peak_index = max((i for i in range(len(power))
                              if 100.0 <= (i + 1) * bin_hz <= 800.0),
                             key=lambda i: power[i], default=0)
        rows.append({
            "time_s": t_center,
            "rpm": rpm,
            "top_frequency_hz": peak_freq,
            "top_frequency_2hz_fraction": near / total,
            "top_order": peak_freq * 60.0 / max(1.0, abs(rpm)),
            "band_420_440_fraction": band_430 / total,
            "low_peak_frequency_hz": (low_peak_index + 1) * bin_hz,
            "low_peak_fraction": power[low_peak_index] / total if power else 0.0,
        })
        if start + n <= len(pre_mono):
            ppre, _ = spectrum_power(pre_mono[start:start + n], n, rate)
            ppost, _ = spectrum_power(post_mono[start:start + n], n, rate)
            for i in range(len(bin_pre)):
                bin_pre[i] += ppre[i]
                bin_post[i] += ppost[i]
            blocks += 1
    # Group sweep tracking by 1000 RPM bins.
    rpm_bins = {}
    for row in rows:
        key = int(max(0.0, min(7999.999, row["rpm"])) // 1000)
        rpm_bins.setdefault(key, []).append(row)
    by_rpm = {}
    for key, items in sorted(rpm_bins.items()):
        by_rpm[f"{key*1000}-{(key+1)*1000}"] = {
            "windows": len(items),
            "mean_top_frequency_hz": sum(r["top_frequency_hz"] for r in items) / len(items),
            "max_top_frequency_2hz_fraction": max(r["top_frequency_2hz_fraction"] for r in items),
            "mean_band_420_440_fraction": sum(r["band_420_440_fraction"] for r in items) / len(items),
            "max_band_420_440_fraction": max(r["band_420_440_fraction"] for r in items),
        }
    # Stage transfer post-IR / pre-IR from averaged 8192-point spectra.
    max_pre = max(bin_pre) if bin_pre else 1.0
    transfer_bins = []
    for i, (pre, post) in enumerate(zip(bin_pre, bin_post)):
        hz = (i + 1) * rate / n
        if 20.0 <= hz <= 1500.0:
            gain = db(math.sqrt(max(1e-30, post)) / math.sqrt(max(1e-30, pre))) if pre > max_pre * 1e-8 else None
            transfer_bins.append({"hz": hz, "gain_db": gain,
                                  "pre_power": pre, "post_power": post})
    valid = [item for item in transfer_bins if item["gain_db"] is not None and 200.0 <= item["hz"] <= 900.0]
    peak_resonance = max(valid, key=lambda item: item["gain_db"]) if valid else None
    near_300 = [item["gain_db"] for item in valid if 280.0 <= item["hz"] <= 360.0 and item["gain_db"] is not None]
    near_700 = [item["gain_db"] for item in valid if 560.0 <= item["hz"] <= 760.0 and item["gain_db"] is not None]
    source_modes = [
        {"hz": 88.0, "amplitude": 0.19894, "decay_s": 0.020},
        {"hz": 112.0, "amplitude": 0.25578, "decay_s": 0.018},
        {"hz": 150.0, "amplitude": 0.12789, "decay_s": 0.015},
        {"hz": 186.0, "amplitude": 0.31262, "decay_s": 0.014},
        {"hz": 218.0, "amplitude": 0.14210, "decay_s": 0.013},
        {"hz": 247.0, "amplitude": 0.42630, "decay_s": 0.014},
        {"hz": 285.0, "amplitude": 0.61818, "decay_s": 0.013},
        {"hz": 326.0, "amplitude": 0.16364, "decay_s": 0.010},
        {"hz": 430.0, "amplitude": 1.00000, "decay_s": 0.015},
        {"hz": 565.0, "amplitude": 0.14087, "decay_s": 0.006},
        {"hz": 634.0, "amplitude": 0.56346, "decay_s": 0.010},
        {"hz": 702.0, "amplitude": 0.48297, "decay_s": 0.008},
        {"hz": 830.0, "amplitude": 0.14087, "decay_s": 0.005},
    ]
    for mode in source_modes:
        mode["Q"] = math.pi * mode["hz"] * mode["decay_s"]
    report = {
        "scenario": SWEEP_ARGS,
        "diagnostics": metadata,
        "stems": stem_stats,
        "sweep_windows": rows,
        "by_rpm_bin": by_rpm,
        "spectrum_bin_hz": rate / n,
        "transfer": {
            "analysis_windows": blocks,
            "peak_200_900_hz": peak_resonance,
            "mean_gain_280_360_hz_db": sum(near_300) / len(near_300) if near_300 else None,
            "mean_gain_560_760_hz_db": sum(near_700) / len(near_700) if near_700 else None,
            "bins": transfer_bins,
        },
        "procedural_ir_modes_near_430": source_modes,
    }
    (directory / "sweep-report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    with open(directory / "sweep-windows.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()) if rows else [])
        writer.writeheader()
        writer.writerows(rows)
    with open(directory / "sweep-transfer.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=["hz", "gain_db", "pre_power", "post_power"])
        writer.writeheader()
        writer.writerows(transfer_bins)
    write_sweep_svg(directory / "sweep-analysis.svg", rows, report["transfer"])
    print(f"sweep stems: {json.dumps(stem_stats, indent=2)}")
    print(f"sweep by RPM: {json.dumps(by_rpm, indent=2)}")
    print(f"transfer peak 200-900 Hz: {peak_resonance}")
    print(f"source 430 Hz mode: {[m for m in source_modes if m['hz'] == 430.0]}")
    return report


LAYER_SCENARIOS = ["v8-warm-idle", "v8-hold2500", "v8-hold4000"]


def run_layers(exe, output, threads, reuse, scenarios, jobs):
    directory = output / "layers"
    directory.mkdir(parents=True, exist_ok=True)
    tasks = []

    def add_task(scenario, wav, flags, stems=None):
        if reuse and wav.exists() and (stems is None or (stems / "base-mix.wav").exists()):
            return
        wav.parent.mkdir(parents=True, exist_ok=True)
        command = [str(exe.resolve())] + MATRIX[scenario] + [
            "--threads", str(threads), "--rate", "48000", "--audio", "--wav", str(wav),
            "--wav-f32", "--audio-diagnostics",
        ]
        if stems is not None:
            command += ["--stem-dir", str(stems)]
        command += flags.split()
        tasks.append(command)

    for scenario in scenarios:
        scenario_dir = directory / scenario
        add_task(scenario, scenario_dir / "standard.wav", "--audio-candidate",
                 scenario_dir / "stems")
        for layer in ("exhaust", "intake", "mechanical", "turbulence"):
            add_task(scenario, scenario_dir / f"layer-{layer}.wav",
                     f"--audio-candidate --layer {layer}")
        add_task(scenario, scenario_dir / "mech+3-mechanical-solo.wav",
                 "--audio-candidate --mechanical-db 3 --layer mechanical")
        add_task(scenario, scenario_dir / "mech+6-mechanical-solo.wav",
                 "--audio-candidate --mechanical-db 6 --layer mechanical")
        add_task(scenario, scenario_dir / "mech+6-mechanical-novalveseat-solo.wav",
                 "--audio-candidate --mechanical-db 6 --valve-seat-gain 0 --layer mechanical")
        add_task(scenario, scenario_dir / "mech+3-mechanical-novalveseat-solo.wav",
                 "--audio-candidate --mechanical-db 3 --valve-seat-gain 0 --layer mechanical")

    def run_task(command):
        subprocess.run(command, check=True, capture_output=True, text=True)
        return command[-4:] if len(command) > 4 else command

    if tasks:
        print(f"layers: rendering {len(tasks)} runs with {jobs} jobs", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
            for _ in pool.map(run_task, tasks):
                pass
    report = {"scenarios": {}, "variants": {
        "standard": ["--audio-candidate"],
        "mech+3": ["--audio-candidate", "--mechanical-db", "3"],
        "mech+6": ["--audio-candidate", "--mechanical-db", "6"],
    }}
    for scenario in scenarios:
        scenario_dir = directory / scenario
        stems_dir = scenario_dir / "stems"
        final_std = scenario_dir / "standard.wav"
        rate, left, right = read_float_wav(final_std)
        standard = analyze(rate, left, right)
        std_stems = analyze_stems(stems_dir)
        base_minus_post = None
        if std_stems["base-mix"]["stereo_rms_dbfs"] > -200 and std_stems["post-mastering"]["stereo_rms_dbfs"] > -200:
            base_minus_post = (std_stems["base-mix"]["stereo_rms_dbfs"]
                               - std_stems["post-mastering"]["stereo_rms_dbfs"])
        entry = {"standard": {"stereo_rms_dbfs": standard["stereo_rms_dbfs"],
                              "mono_rms_dbfs": standard["mono_rms_dbfs"],
                              "peak_dbfs": standard["peak_dbfs"],
                              "octave_bands_dbfs": standard["octave_bands_dbfs"]},
                 "stems_pre_post": std_stems,
                 "base_mix_minus_post_mastering_db": base_minus_post,
                 "layer_solo_dbfs": {}, "mechanical_variants": {}}
        for layer in ("exhaust", "intake", "mechanical", "turbulence"):
            path = scenario_dir / f"layer-{layer}.wav"
            lr, ll, rr = read_float_wav(path)
            info = analyze(lr, ll, rr)
            entry["layer_solo_dbfs"][layer] = {
                "stereo_rms_dbfs": info["stereo_rms_dbfs"],
                "mono_rms_dbfs": info["mono_rms_dbfs"],
                "peak_dbfs": info["peak_dbfs"],
                "relative_to_standard_final_db": info["stereo_rms_dbfs"] - standard["stereo_rms_dbfs"],
                "octave_bands_dbfs": info["octave_bands_dbfs"],
            }
        for label, mech_db in (("mech+3", 3), ("mech+6", 6)):
            solo_path = scenario_dir / f"{label}-mechanical-solo.wav"
            nova_path = scenario_dir / f"{label}-mechanical-novalveseat-solo.wav"
            sr, sl, s_r = read_float_wav(solo_path)
            sinfo = analyze(sr, sl, s_r)
            nr, nl, n_r = read_float_wav(nova_path)
            ninfo = analyze(nr, nl, n_r)
            entry["mechanical_variants"][label] = {
                "mechanical_solo_rms_dbfs": sinfo["stereo_rms_dbfs"],
                "mechanical_solo_relative_to_standard_final_db":
                    sinfo["stereo_rms_dbfs"] - standard["stereo_rms_dbfs"],
                "mechanical_solo_minus_valveseat_rms_db":
                    sinfo["stereo_rms_dbfs"] - ninfo["stereo_rms_dbfs"],
                "mechanical_solo_bands_dbfs": sinfo["octave_bands_dbfs"],
            }
        report["scenarios"][scenario] = entry
        print(f"layers {scenario}: stems={json.dumps(std_stems)}")
        print(f"  solos={json.dumps(entry['layer_solo_dbfs'])}")
        print(f"  mech variants={json.dumps(entry['mechanical_variants'])}", flush=True)
    (directory / "layers-report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def analyze_stems(stems_dir):
    result = {}
    for name in ("raw-exhaust", "pre-ir", "post-ir", "post-mastering", "base-mix", "final-mix"):
        rate, left, right = read_float_wav(stems_dir / f"{name}.wav")
        mono = mono_of(left, right)
        result[name] = {
            "stereo_rms_dbfs": db(math.sqrt((sum(v * v for v in left) + sum(v * v for v in right))
                                            / (2 * len(left)))),
            "mono_rms_dbfs": rms_db(mono),
            "peak_dbfs": db(max(max(map(abs, left)), max(map(abs, right)))),
        }
    return result


def run_events(exe, output, threads, reuse, jobs):
    directory = output / "events"
    directory.mkdir(parents=True, exist_ok=True)
    report = {}
    # Prepare all event render commands and run them in parallel.
    event_tasks = []
    start_dir = directory / "start"
    start_wav = start_dir / "start.wav"
    start_trace = start_dir / "start.csv"
    start_stems = start_dir / "stems"
    if not (reuse and start_wav.exists() and start_trace.exists() and (start_stems / "final-mix.wav").exists()):
        start_dir.mkdir(parents=True, exist_ok=True)
        event_tasks.append([str(exe.resolve())] + MATRIX["v8-start"] + [
            "--threads", str(threads), "--rate", "48000", "--audio", "--audio-candidate",
            "--wav", str(start_wav), "--wav-f32", "--stem-dir", str(start_stems),
            "--trace", str(start_trace), "--audio-diagnostics",
        ])
    shutdown_paths = {}
    for label, extra in (("standard", "--audio-candidate"),
                         ("shutdown-tail", "--audio-candidate --shutdown-tail")):
        sdir = directory / f"shutdown-{label}"
        sdir.mkdir(parents=True, exist_ok=True)
        wav = sdir / "shutdown.wav"
        trace = sdir / "shutdown.csv"
        stems = sdir / "stems"
        shutdown_paths[label] = (wav, trace, stems, sdir)
        if not (reuse and wav.exists() and trace.exists() and (stems / "final-mix.wav").exists()):
            event_tasks.append([str(exe.resolve())] + MATRIX["v8-shutdown"] + [
                "--threads", str(threads), "--rate", "48000", "--audio", "--wav", str(wav),
                "--wav-f32", "--stem-dir", str(stems), "--trace", str(trace),
                "--audio-diagnostics",
            ] + extra.split())
    limiter_dir = directory / "limiter"
    limiter_dir.mkdir(parents=True, exist_ok=True)
    limiter_wav = limiter_dir / "limiter.wav"
    limiter_trace = limiter_dir / "limiter.csv"
    if not (reuse and limiter_wav.exists() and limiter_trace.exists()):
        event_tasks.append([str(exe.resolve())] + MATRIX["v8-limiter"] + [
            "--threads", str(threads), "--rate", "48000", "--audio", "--audio-candidate",
            "--wav", str(limiter_wav), "--wav-f32", "--trace", str(limiter_trace),
            "--audio-diagnostics",
        ])

    def run_task(command):
        subprocess.run(command, check=True, capture_output=True, text=True)

    if event_tasks:
        print(f"events: rendering {len(event_tasks)} runs with {jobs} jobs", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
            list(pool.map(run_task, event_tasks))
    # Startup stage/catch timing.
    rate_start = read_float_wav(start_wav)[0]
    times, rpms = read_trace_times_rpm(start_trace)
    start_entry = {"trace_rpm_first_above_750_s": None}
    for t, rpm in zip(times, rpms):
        if abs(rpm) > 750.0:
            start_entry["trace_rpm_first_above_750_s"] = t
            break
    for name in ("raw-exhaust", "post-mastering", "base-mix", "final-mix"):
        rate, left, right = read_float_wav(start_stems / f"{name}.wav")
        mono = mono_of(left, right)
        env = envelope_db(mono, rate, 0.01)
        for threshold in (-60.0, -40.0):
            index = next((i for i, value in enumerate(env) if value >= threshold), None)
            key = f"{name}_first_above_{abs(int(threshold))}dbfs_s"
            start_entry[key] = index * 0.01 if index is not None else None
    start_entry["envelope_10ms_post_mastering_dbfs"] = envelope_db(
        mono_of(*read_float_wav(start_stems / "post-mastering.wav")[1:]),
        read_float_wav(start_stems / "post-mastering.wav")[0], 0.01)
    start_entry["envelope_10ms_base_mix_dbfs"] = envelope_db(
        mono_of(*read_float_wav(start_stems / "base-mix.wav")[1:]),
        read_float_wav(start_stems / "base-mix.wav")[0], 0.01)
    report["start"] = start_entry
    # Shutdown standard vs opt-in tail.
    shutdown_entries = {}
    for label in ("standard", "shutdown-tail"):
        wav, trace, stems, sdir = shutdown_paths[label]
        diag = {}
        rate, left, right = read_float_wav(wav)
        mono = mono_of(left, right)
        env = envelope_db(mono, rate, 0.01)  # 10 ms grid, 500 bins for 5 s
        # "quiet time" = last 10 ms block at or above -60 dBFS.
        last_loud = max((i for i, value in enumerate(env) if value >= -60.0), default=-1)
        last_50 = max((i for i, value in enumerate(env) if value >= -50.0), default=-1)
        max_fall = 0.0
        max_fall_time = None
        for i in range(1, len(env)):
            fall = env[i - 1] - env[i]
            if fall > max_fall:
                max_fall = fall
                max_fall_time = i * 0.01
        sr, sl, sr2 = read_float_wav(stems / "post-mastering.wav")
        smono = mono_of(sl, sr2)
        senv = envelope_db(smono, sr, 0.01)
        br, bl, br2 = read_float_wav(stems / "base-mix.wav")
        bmono = mono_of(bl, br2)
        benv = envelope_db(bmono, br, 0.01)
        shutdown_entries[label] = {
            "diagnostics": diag,
            "stereo_rms_dbfs": analyze(rate, left, right)["stereo_rms_dbfs"],
            "peak_dbfs": analyze(rate, left, right)["peak_dbfs"],
            "last_above_minus60_s": (last_loud + 1) * 0.01 if last_loud >= 0 else None,
            "last_above_minus50_s": (last_50 + 1) * 0.01 if last_50 >= 0 else None,
            "max_10ms_fall_db": max_fall,
            "max_fall_time_s": max_fall_time,
            "fall_2p2_2p7_db": (max(env[int(2.2 * 100):int(2.7 * 100)]) -
                                 min(env[int(2.2 * 100):int(2.7 * 100)])),
            "tail_levels_at_2p2_2p4_2p7_3p0_3p5_s_db":
                {f"{t:.1f}": env[min(len(env) - 1, int(t * 100)) - 1]
                 for t in (2.2, 2.4, 2.7, 3.0, 3.5)},
            "post_mastering_last_above_minus60_s":
                (max((i for i, value in enumerate(senv) if value >= -60.0), default=-1) + 1) * 0.01,
            "base_mix_last_above_minus60_s":
                (max((i for i, value in enumerate(benv) if value >= -60.0), default=-1) + 1) * 0.01,
            "final_envelope_10ms_dbfs": env,
        }
    report["shutdown"] = shutdown_entries
    # Limiter: trace limiter flag and audio modulation.
    transitions = []
    prior = None
    with open(limiter_trace, newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle):
            flag = int(float(row["limiter"]))
            if prior is not None and flag != prior:
                transitions.append({"time_s": float(row["time_s"]), "value": flag,
                                    "rpm": float(row["rpm"])})
            prior = flag
    periods = []
    for a, b in zip(transitions, transitions[1:]):
        if a["value"] == 1 and b["value"] == 0:
            periods.append(b["time_s"] - a["time_s"])
    full_cycles = [transitions[i + 2]["time_s"] - transitions[i]["time_s"]
                   for i in range(0, len(transitions) - 2)
                   if transitions[i]["value"] == 1 and transitions[i + 2]["value"] == 1]
    mean_period = sum(full_cycles) / len(full_cycles) if full_cycles else None
    rate, left, right = read_float_wav(limiter_wav)
    mono = mono_of(left, right)
    env = envelope_db(mono, rate, 0.01)
    settled = env[150:]
    mean_env = sum(settled) / len(settled)
    centered = [value - mean_env for value in settled]
    nfft = 1
    while nfft * 2 <= len(centered):
        nfft *= 2
    padded = centered[:nfft] + [0.0] * (nfft - len(centered[:nfft]))
    spectrum = fft(padded)
    frequencies = [(abs(spectrum[k]), k * 100.0 / nfft) for k in range(1, nfft // 2)]
    peak_mod = max(frequencies) if frequencies else (0.0, 0.0)
    limiter_envelope = {
        "transitions": len(transitions),
        "on_off_cycles": len(full_cycles),
        "mean_full_cycle_period_s": mean_period,
        "mean_full_cycle_frequency_hz": 1.0 / mean_period if mean_period else None,
        "on_time_mean_s": sum(periods) / len(periods) if periods else None,
        "envelope_10ms_peak_modulation_hz": peak_mod[1],
        "envelope_std_db": math.sqrt(sum(v * v for v in centered) / max(1, len(centered))),
        "first_transitions": transitions[:12],
        "final_envelope_10ms_dbfs": env,
    }
    report["limiter"] = limiter_envelope
    (directory / "events-report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"start: {json.dumps({k: v for k, v in start_entry.items() if 'envelope' not in k}, indent=2)}")
    for label, entry in shutdown_entries.items():
        print(f"shutdown {label}: {json.dumps({k: v for k, v in entry.items() if 'envelope' not in k}, indent=2)}")
    print(f"limiter: transitions={limiter_envelope['transitions']} "
          f"cycles={limiter_envelope['on_off_cycles']} "
          f"period={limiter_envelope['mean_full_cycle_period_s']} "
          f"freq={limiter_envelope['mean_full_cycle_frequency_hz']} "
          f"env_mod_hz={limiter_envelope['envelope_10ms_peak_modulation_hz']}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--mode", action="append", choices=["sweep", "layers", "events", "all"],
                        help="diagnostic mode (repeatable; default sweep)")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--reuse", action="store_true")
    parser.add_argument("--scenario", action="append", choices=sorted(MATRIX))
    parser.add_argument("--audio-args", default="--audio-candidate",
                        help="audio options forwarded to the sweep render")
    args = parser.parse_args()
    modes = args.mode or ["sweep"]
    if "all" in modes:
        modes = ["sweep", "layers", "events"]
    exe = args.exe.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    for mode in modes:
        if mode == "sweep":
            run_sweep(exe, args.output, args.threads, args.reuse, args.audio_args.split())
        elif mode == "layers":
            run_layers(exe, args.output, args.threads, args.reuse,
                       args.scenario or LAYER_SCENARIOS, args.jobs)
        elif mode == "events":
            run_events(exe, args.output, args.threads, args.reuse, args.jobs)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
