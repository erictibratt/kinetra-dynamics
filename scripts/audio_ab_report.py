#!/usr/bin/env python3
"""Generate objective metric deltas and legacy 16-bit matched pairs.

For human listening pairs use scripts/audio_isolation.py, which renders 32-bit
float stereo WAVs (--wav-f32), level-matches in the float domain and only then
quantizes dithered stereo 16-bit pairs. The old write_matched_pair() helper
operates on already-quantized 16-bit mono renders and can attenuate both clips
to a quiet candidate's level; it is retained only for legacy metric tooling.
"""

import argparse
import csv
import json
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_regression import analyze_wave, write_matched_pair


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--legacy-dir", required=True, type=pathlib.Path)
    parser.add_argument("--candidate-dir", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--json", type=pathlib.Path)
    parser.add_argument("--scenario", action="append")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    names = args.scenario or [p.stem for p in sorted(args.legacy_dir.glob("*.wav"))
                              if not p.stem.endswith("repeat") and "-96k" not in p.stem]
    report = {}
    for name in names:
        legacy_wav = args.legacy_dir / f"{name}.wav"
        candidate_wav = args.candidate_dir / f"{name}.wav"
        if not legacy_wav.exists() or not candidate_wav.exists():
            continue
        legacy_trace = args.legacy_dir / f"{name}.csv"
        candidate_trace = args.candidate_dir / f"{name}.csv"
        legacy = analyze_wave(legacy_wav, legacy_trace)
        candidate = analyze_wave(candidate_wav, candidate_trace)
        gain = legacy["mono_rms_dbfs"] - candidate["mono_rms_dbfs"]
        band_delta = {key: candidate["octave_bands_dbfs"][key] - legacy["octave_bands_dbfs"][key] + gain
                      for key in legacy["octave_bands_dbfs"] if key in candidate["octave_bands_dbfs"]}
        order_delta = {}
        for key, value in legacy.get("orders", {}).get("key_orders_dbfs", {}).items():
            other = candidate.get("orders", {}).get("key_orders_dbfs", {}).get(key)
            if other is not None:
                order_delta[key] = other - value + gain
        write_matched_pair(args.output, legacy_wav, candidate_wav, name)
        report[name] = {
            "candidate_gain_to_match_legacy_db": gain,
            "legacy": {k: legacy[k] for k in (
                "sample_rate_hz", "frames", "duration_s", "stereo_rms_dbfs", "mono_rms_dbfs",
                "peak_dbfs", "crest_db", "clipped_frames", "octave_bands_dbfs", "transient", "stereo")},
            "candidate": {k: candidate[k] for k in (
                "sample_rate_hz", "frames", "duration_s", "stereo_rms_dbfs", "mono_rms_dbfs",
                "peak_dbfs", "crest_db", "clipped_frames", "octave_bands_dbfs", "transient", "stereo")},
            "rms_matched_octave_delta_db": band_delta,
            "rms_matched_key_order_delta_db": order_delta,
            "matched_pair": {
                "legacy": str(args.output / f"{name}-legacy.wav"),
                "candidate": str(args.output / f"{name}-candidate.wav"),
            },
        }
        print(f"{name}: level-match gain {gain:+.2f} dB, "
              f"max |octave delta| {max(abs(v) for v in band_delta.values()):.2f} dB, "
              f"max |order delta| {max([abs(v) for v in order_delta.values()] or [0]):.2f} dB")
    serialized = json.dumps(report, indent=2) + "\n"
    if args.json:
        args.json.write_text(serialized, encoding="utf-8")
    (args.output / "ab-report.json").write_text(serialized, encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
