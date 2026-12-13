#!/usr/bin/env python3
"""Render the complete V8 audio scenario matrix, traces and diagnostics."""

import argparse
import json
import pathlib
import subprocess

from audio_analysis import analyze


SCENARIOS = {
    "start": 2.4, "cold-idle": 6, "warm-idle": 6, "steady": 5, "slow-sweep": 8,
    "rapid-rev": 4, "full-load": 8, "partial-load": 5, "release": 5, "braking": 5,
    "limiter": 5, "shutdown": 5,
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=pathlib.Path)
    parser.add_argument("--config", type=pathlib.Path, default=pathlib.Path("configs/v8.json"))
    parser.add_argument("--output", type=pathlib.Path, default=pathlib.Path("captures/audio"))
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--scenario", action="append", choices=SCENARIOS)
    parser.add_argument("--rate", type=int, choices=(48000, 96000), default=48000)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    summary_file = args.output / "summary.json"
    summaries = json.loads(summary_file.read_text(encoding="utf-8")) if summary_file.exists() and args.scenario else {}
    for name in args.scenario or SCENARIOS:
        wav = args.output / f"{name}.wav"
        trace = args.output / f"{name}.csv"
        print(f"Recording {name}", flush=True)
        result = subprocess.run([str(args.exe.resolve()), "--config", str(args.config.resolve()), "--scenario", name,
                                 "--seconds", str(SCENARIOS[name]), "--threads", str(args.threads),
                                 "--rate", str(args.rate), "--wav", str(wav), "--trace", str(trace)],
                                check=True, capture_output=True, text=True)
        (args.output / f"{name}.log").write_text(result.stdout, encoding="utf-8")
        metrics = analyze(wav, 0, None, trace, args.output / f"{name}.svg")
        (args.output / f"{name}.json").write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
        summaries[name] = {key: metrics[key] for key in ("duration_s", "stereo_rms_dbfs", "peak_dbfs", "clipped_frames")}
    summary_file.write_text(json.dumps(summaries, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
