#!/usr/bin/env python3
"""Compare V8 breathing and exhaust acoustics at two spatial resolutions."""

import argparse
import csv
import json
import pathlib
import statistics
import subprocess

from audio_analysis import analyze
from dyno_report import evaluate


def operating_point(trace, start, end):
    with trace.open(newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if start <= float(row["time_s"]) <= end]
    if len(rows) < 2:
        raise ValueError(f"{trace} has too few samples in the high-speed analysis window")
    values = {}
    for column in ("rpm", "shaft_nm", "power_w", "plenum_pa", "collector_pa", "collector_k",
                   "cyl1_charge_fresh_kg", "cyl1_charge_residual_kg", "indicated_nm", "friction_nm"):
        values[column] = statistics.fmean(float(row[column]) for row in rows)
    values["peak_cyl1_pa"] = max(float(row["cyl1_pa"]) for row in rows)
    elapsed = float(rows[-1]["time_s"]) - float(rows[0]["time_s"])
    values["fuel_kg_s"] = (float(rows[-1]["fuel_kg"]) - float(rows[0]["fuel_kg"])) / elapsed
    return values


def run(args, source, resolution, start, end):
    folder = args.output / f"{resolution:g}mm"
    folder.mkdir(parents=True, exist_ok=True)
    config = folder / "engine.json"
    trace = folder / "trace.csv"
    wav = folder / "exhaust.wav"
    log = folder / "run.txt"
    config.write_text(json.dumps({**source, "cell_size_m": resolution / 1000}, indent=2) + "\n", encoding="utf-8")
    command = [str(args.exe.resolve()), "--config", str(config), "--scenario", "full-load",
               "--seconds", str(args.seconds), "--threads", str(args.threads), "--layer", "exhaust",
               "--rate", "48000", "--trace", str(trace), "--wav", str(wav)]
    print(f"Running {resolution:g} mm", flush=True)
    result = subprocess.run(command, capture_output=True, text=True)
    log.write_text(result.stdout + result.stderr, encoding="utf-8")
    if result.returncode:
        raise SystemExit(f"Simulator exited with {result.returncode}. See {log}")
    print(result.stdout.strip(), flush=True)
    points = evaluate(trace, 0.95, 250)
    metrics = analyze(wav, start, end, trace, folder / "exhaust-spectrum.svg")
    return {
        "resolution_mm": resolution,
        "high_speed": operating_point(trace, start, end),
        "dyno_bins": points,
        "audio": metrics,
        "exe_summary": result.stdout.splitlines(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=pathlib.Path, default=pathlib.Path("out/kinetra_cli.exe"))
    parser.add_argument("--config", type=pathlib.Path, default=pathlib.Path("configs/v8.json"))
    parser.add_argument("--output", type=pathlib.Path, default=pathlib.Path("captures/mesh-study"))
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--seconds", type=float, default=7.6)
    parser.add_argument("--coarse-mm", type=float, default=20)
    parser.add_argument("--fine-mm", type=float, default=10)
    args = parser.parse_args()
    if not (6.6 <= args.seconds <= 120 and 1 <= args.threads <= 12
            and 1 <= args.fine_mm < args.coarse_mm <= 20):
        parser.error("require 6.6–120 seconds, 1–12 threads and ordered 1–20 mm cell sizes")
    start = max(6.15, args.seconds - 0.8)
    end = args.seconds
    source = json.loads(args.config.read_text(encoding="utf-8"))
    coarse = run(args, source, args.coarse_mm, start, end)
    fine = run(args, source, args.fine_mm, start, end)
    bands = coarse["audio"]["band_levels_dbfs"]
    report = {
        "high_speed_window_s": [start, end],
        "coarse": coarse,
        "fine": fine,
        "fine_minus_coarse": {
            "high_speed": {column: fine["high_speed"][column] - value for column, value in coarse["high_speed"].items()},
            "exhaust_bands_db": {band: fine["audio"]["band_levels_dbfs"][band] - value for band, value in bands.items()},
        },
    }
    (args.output / "comparison.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
