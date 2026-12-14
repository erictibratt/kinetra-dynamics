#!/usr/bin/env python3
"""Compare V8 intake topologies with fixed cam, runner and exhaust settings."""

import argparse
import csv
import json
import math
import pathlib
import statistics
import subprocess

from audio_analysis import analyze
from dyno_report import evaluate, plot
from mesh_study import operating_point


def configurations(source):
    baseline = {**source, "intake_layout": 0, "intake_flap_loss_coefficient": 0}
    equal_area = {**baseline,
                  "throttle_diameter_m": source.get("throttle_diameter_m", 0.079) / math.sqrt(2),
                  "airbox_diameter_m": source.get("airbox_diameter_m", 0.083) / math.sqrt(2)}
    larger = {**baseline, "throttle_diameter_m": 0.069, "airbox_diameter_m": 0.075,
              "intake_flap_loss_coefficient": 4}
    return {"single": baseline,
            "shared-equal-area": {**equal_area, "intake_layout": 1},
            "split-equal-area": {**equal_area, "intake_layout": 2},
            "shared-69mm": {**larger, "intake_layout": 1},
            "split-69mm": {**larger, "intake_layout": 2}}


def run(args, name, config):
    folder = args.output / name
    folder.mkdir(parents=True, exist_ok=True)
    config_path, trace, wav = folder / "engine.json", folder / "trace.csv", folder / "intake.wav"
    config_path.write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")
    command = [str(args.exe.resolve()), "--config", str(config_path), "--scenario", "full-load",
               "--seconds", "8", "--threads", str(args.threads), "--layer", "intake",
               "--trace", str(trace), "--wav", str(wav)]
    print(f"Running {name}", flush=True)
    result = subprocess.run(command, capture_output=True, text=True)
    (folder / "run.txt").write_text(result.stdout + result.stderr, encoding="utf-8")
    if result.returncode:
        raise SystemExit(f"{name} exited with {result.returncode}; see {folder / 'run.txt'}")
    print("\n".join(result.stdout.splitlines()[:2]), flush=True)
    points = evaluate(trace, 0.95, 50)
    plot(points, folder / "dyno.svg")
    start, end = 6.8, 7.6
    with trace.open(newline="") as stream:
        hold = [row for row in csv.DictReader(stream) if start <= float(row["time_s"]) <= end]
    flows = [[float(row[f"inlet{i}_flow_m3_s"]) for row in hold] for i in range(2)]
    bank_delta = [float(row["plenum0_pa"]) - float(row["plenum1_pa"]) for row in hold]
    return {
        "rated_bins": [point for point in points if point["band_rpm"] in (4500, 6000, 7800)],
        "high_speed": operating_point(trace, start, end),
        "plenum_difference_rms_pa": math.sqrt(statistics.fmean(value * value for value in bank_delta)),
        "inlet_flow_mean_m3_s": [statistics.fmean(flow) for flow in flows],
        "inlet_flow_correlation": statistics.correlation(*flows) if all(statistics.pstdev(flow) for flow in flows) else None,
        "audio": analyze(wav, start, end, trace, folder / "intake-spectrum.svg"),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=pathlib.Path, default=pathlib.Path("out/kinetra_cli.exe"))
    parser.add_argument("--config", type=pathlib.Path, default=pathlib.Path("configs/v8-single-intake.json"))
    parser.add_argument("--output", type=pathlib.Path, default=pathlib.Path("captures/intake-layout"))
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--variant", action="append", choices=configurations({}).keys())
    parser.add_argument("--thermal", action="store_true")
    args = parser.parse_args()
    source = json.loads(args.config.read_text(encoding="utf-8"))
    variants = configurations(source)
    args.output.mkdir(parents=True, exist_ok=True)
    summary = {}
    for name in args.variant or variants:
        config = {**variants[name], "gas_model": int(args.thermal)}
        summary[name] = run(args, name, config)
        (args.output / "comparison.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
