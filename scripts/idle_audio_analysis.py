#!/usr/bin/env python3
"""Band-ratio scanner for intermittent idle exhaust tones in PCM WAV files.

Reports per-window RMS-relative band energies around the procedural impulse
response resonances (900-1100 Hz and 1300-1500 Hz) and the 500-800 Hz band
relative to the engine fundamental band (40-120 Hz).  Uses only the standard
library and the FFT in scripts/audio_analysis.py.
"""

import argparse
import json
import math
import pathlib
import struct
import sys
import wave

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from audio_analysis import fft


def read_mono(path, begin, end):
    with wave.open(str(path), "rb") as wav:
        rate = wav.getframerate()
        channels = wav.getnchannels()
        if wav.getsampwidth() != 2 or channels not in (1, 2):
            raise ValueError(f"{path} requires mono or stereo 16-bit PCM")
        first = round(rate * begin)
        stop = wav.getnframes() if end is None else min(wav.getnframes(), round(rate * end))
        if not 0 <= first < stop:
            raise ValueError(f"empty range in {path}")
        wav.setpos(first)
        raw = wav.readframes(stop - first)
    values = struct.unpack("<" + "h" * (len(raw) // 2), raw)
    gain = 1.0 / 32768.0
    if channels == 1:
        return rate, [v * gain for v in values]
    return rate, [0.5 * (values[i] + values[i + 1]) * gain for i in range(0, len(values), 2)]


def band_ratio(magnitudes, bin_hz, low, high, ref_low, ref_high):
    def energy(a, b):
        first = max(1, int(math.ceil(a / bin_hz)))
        last = min(len(magnitudes) - 1, int(math.floor(b / bin_hz)))
        return math.sqrt(sum(magnitudes[i] ** 2 for i in range(first, last + 1)))
    reference = energy(ref_low, ref_high)
    return energy(low, high) / max(reference, 1e-12)


def analyze(path, begin, end, step):
    rate, mono = read_mono(path, begin, end)
    hop = max(1, int(round(rate * step)))
    n = 1 << (max(1, int(round(rate * step))).bit_length() - 1)
    rows = []
    for start in range(0, len(mono) - n + 1, hop):
        window = mono[start:start + n]
        taper = [0.5 - 0.5 * math.cos(2 * math.pi * i / max(1, n - 1)) for i in range(n)]
        transformed = fft([x * w for x, w in zip(window, taper)])
        gain = 2.0 / sum(taper)
        magnitudes = [abs(x) * gain for x in transformed[:n // 2 + 1]]
        bin_hz = rate / n
        rms = math.sqrt(sum(x * x for x in window) / n)
        rows.append({
            "t_s": round(begin + start / rate, 3),
            "rms": round(rms, 5),
            "r500_800": round(band_ratio(magnitudes, bin_hz, 500, 800, 40, 120), 4),
            "r900_1100": round(band_ratio(magnitudes, bin_hz, 900, 1100, 40, 120), 4),
            "r1300_1500": round(band_ratio(magnitudes, bin_hz, 1300, 1500, 40, 120), 4),
        })

    def summary(key):
        values = [row[key] for row in rows]
        if not values:
            return {}
        median = sorted(values)[len(values) // 2]
        return {
            "min": min(values), "median": median, "max": max(values),
            "max_over_min": round(max(values) / max(min(values), 1e-9), 2),
        }

    return {
        "path": str(path), "rate": rate, "begin": begin, "end": end, "step": step,
        "rows": rows,
        "summary": {k: summary(k) for k in ("r500_800", "r900_1100", "r1300_1500")},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", help="16-bit mono/stereo PCM WAV files")
    parser.add_argument("--begin", type=float, default=0.0)
    parser.add_argument("--end", type=float, default=None)
    parser.add_argument("--step", type=float, default=1.0)
    parser.add_argument("--json", type=pathlib.Path)
    args = parser.parse_args()
    reports = []
    for path in args.paths:
        report = analyze(path, args.begin, args.end, args.step)
        reports.append(report)
        print(f"\n{path} rate={report['rate']} begin={args.begin} end={args.end}")
        for row in report["rows"]:
            print(f"t={row['t_s']:6.2f} rms={row['rms']:.4f} "
                  f"r500-800={row['r500_800']:.4f} r900-1100={row['r900_1100']:.4f} "
                  f"r1300-1500={row['r1300_1500']:.4f}")
        print("summary:", json.dumps(report["summary"], sort_keys=True))
    if args.json:
        args.json.write_text(json.dumps(reports, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
