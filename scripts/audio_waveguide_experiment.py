"""Reproduce the opt-in geometry-based audio listening experiment."""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import welch, csd


ROOT = Path("captures/audio-waveguide")
EXE = Path("build/physical-audio/kinetra_cli.exe")
RATE = 48000
CASES = {
    "v8-warm-idle": ["--engine", "v8", "--scenario", "warm-idle", "--seconds", "6"],
    "v8-hold4000": ["--engine", "v8", "--scenario", "dyno-hold", "--target-rpm", "4000", "--pedal", "0.55", "--seconds", "3.5"],
    "v8-rapid-rev": ["--engine", "v8", "--scenario", "rapid-rev", "--seconds", "4"],
    "boxer6-hold4000": ["--engine", "boxer6", "--scenario", "dyno-hold", "--target-rpm", "4000", "--pedal", "0.5", "--seconds", "3.5"],
    "inline4-hold4000": ["--engine", "inline4", "--scenario", "dyno-hold", "--target-rpm", "4000", "--pedal", "0.5", "--seconds", "3.5"],
}
DIRECT = ["--source", "volume-monopole", "--exhaust-ir", "dry", "--exhaust-input-hz", "4500"]
GUIDE = ["--source", "waveguide", "--exhaust-ir", "dry", "--exhaust-input-hz", "4500"]
TEMPERATURES = {"v8-warm-idle": (524, 320), "v8-hold4000": (1093, 845)}


def render(variant, scenario, flags, *, offset=0):
    folder = ROOT / variant / scenario
    folder.mkdir(parents=True, exist_ok=True)
    command = [str(EXE), *CASES[scenario], "--threads", "3", "--wav-f32", "--audio-diagnostics",
               "--wav", str(folder / "final.wav"), "--trace", str(folder / "trace.csv"),
               "--stem-dir", str(folder / "stems"), *flags]
    if offset:
        command.extend(["--listener-offset", str(offset)])
    completed = subprocess.run(command, capture_output=True, text=True)
    (folder / "command.json").write_text(json.dumps(command, indent=2), encoding="utf-8")
    (folder / "render.log").write_text(completed.stdout + completed.stderr, encoding="utf-8")
    if completed.returncode != 0:
        raise RuntimeError(f"{variant}/{scenario}: {completed.stderr}")
    print(variant, scenario, flush=True)


def read(path):
    rate, x = wavfile.read(path)
    if rate != RATE or x.dtype.kind != "f" or not np.isfinite(x).all():
        raise ValueError(f"Expected finite float WAV at {RATE} Hz: {path}")
    return x.astype(float)


def measures(x):
    ac = x - x.mean(axis=0)
    f, p = welch(ac, RATE, nperseg=RATE // 4, axis=0)
    p = p.mean(axis=1)
    dominant = f[np.argmax(p)]
    return {
        "rms_db": float(10 * np.log10(np.mean(x ** 2))),
        "peak_db": float(20 * np.log10(np.max(np.abs(x)))),
        "crest_db": float(10 * np.log10(np.max(np.abs(ac)) ** 2 / np.mean(ac ** 2))),
        "dominant_hz": float(dominant),
        "dominant_24hz_pct": float(100 * p[np.abs(f - dominant) <= 12].sum() / p.sum()),
        "bands_db": {f"{a}-{b}": float(10 * np.log10(max(p[(f >= a) & (f < b)].sum() / p.sum(), 1e-30)))
                     for a, b in [(20, 100), (100, 250), (250, 500), (500, 1000), (1000, 4000), (4000, 8000)]},
    }


def match_and_write(folder, filenames, clips):
    normalized = [x / np.sqrt(np.mean(x ** 2)) for x in clips]
    gain = 0.85 / max(np.max(abs(x)) for x in normalized)
    folder.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(42)
    for name, x in zip(filenames, normalized):
        x = x * gain
        wavfile.write(folder / (name + ".wav"), RATE,
                      np.rint(x * 32767 + rng.random(x.shape) - rng.random(x.shape)).astype(np.int16))
    # Convenient stereo sequence of the level-matched steady portions.
    # The file order is encoded in the filename and metrics report.
    tail = min(2 * RATE, min(len(x) for x in normalized))
    silence = np.zeros((RATE // 4, 2))
    pieces = []
    fade = np.linspace(0, 1, 480)[:, None]
    for x in normalized:
        clip = x[-tail:].copy() * gain
        clip[:480] *= fade
        clip[-480:] *= fade[::-1]
        pieces.extend([clip, silence])
    combined = np.concatenate(pieces[:-1])
    wavfile.write(folder / "comparison-sequence.wav", RATE,
                  np.rint(combined * 32767 + rng.random(combined.shape) - rng.random(combined.shape)).astype(np.int16))


def phase_comparison(direct, guide):
    # Compare source signals at the same physical time before spatial rendering.
    # The coherence and phase of the strongest direct-source bins in the
    # prospective 500-800 Hz overlap band determine if a blind crossover is safe.
    f, p = welch(direct, RATE, nperseg=RATE // 4, axis=0)
    _, q = welch(guide, RATE, nperseg=RATE // 4, axis=0)
    _, cross = csd(direct, guide, RATE, nperseg=RATE // 4, axis=0)
    band = np.flatnonzero((f >= 500) & (f <= 800))
    strongest = band[np.argsort(p[band, 0])[-5:]]
    return [{"hz": float(f[k]), "coherence": float(abs(cross[k, 0]) ** 2 / (p[k, 0] * q[k, 0])),
             "phase_deg": float(np.angle(cross[k, 0], deg=True)),
             "guide_over_cfd_db": float(10 * np.log10(q[k, 0] / p[k, 0]))} for k in strongest]


def alignment(entries):
    # Even granting independent gain and delay for each steady case, check
    # whether the coherent overlap bins can be aligned within 1 dB and 10 deg.
    coherent = [entry for entry in entries if entry["coherence"] >= 0.8]
    if not coherent:
        return {"coherent_bins": 0}
    f = np.array([entry["hz"] for entry in coherent])
    phase = np.array([entry["phase_deg"] for entry in coherent])
    gain = np.array([entry["guide_over_cfd_db"] for entry in coherent])
    delays = np.linspace(-0.005, 0.005, 2001)
    residual = (phase[None, :] - 360 * delays[:, None] * f[None, :] + 180) % 360 - 180
    best = int(np.argmin(np.max(np.abs(residual), axis=1)))
    return {
        "coherent_bins": len(coherent),
        "best_delay_s": float(delays[best]),
        "max_phase_residual_deg": float(np.max(np.abs(residual[best]))),
        "best_gain_correction_db": float(-0.5 * (gain.min() + gain.max())),
        "min_max_gain_residual_db": float(0.5 * (gain.max() - gain.min())),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reuse-controls", action="store_true", help="reuse previous standard and direct renders")
    parser.add_argument("--analyze-only", action="store_true")
    args = parser.parse_args()
    for scenario in CASES:
        if args.analyze_only:
            break
        if not args.reuse_controls or not (ROOT / "standard" / scenario / "final.wav").exists():
            render("standard", scenario, [])
        render("waveguide", scenario, GUIDE)
        if scenario.startswith("v8-"):
            if not args.reuse_controls or not (ROOT / "direct" / scenario / "final.wav").exists():
                render("direct", scenario, DIRECT)
        if scenario in TEMPERATURES:
            hot, cold = TEMPERATURES[scenario]
            flags = [*GUIDE, "--waveguide-hot-k", str(hot), "--waveguide-outlet-k", str(cold)]
            render("waveguide-thermal", scenario, flags)
            render("waveguide-offset", scenario, flags, offset=0.8)
    report = {}
    for scenario in CASES:
        selected = ["standard", "waveguide"]
        if scenario.startswith("v8-"):
            selected.insert(1, "direct")
        if scenario in TEMPERATURES:
            selected.extend(["waveguide-thermal", "waveguide-offset"])
        report[scenario] = {}
        clips = []
        for variant in selected:
            directory = ROOT / variant / scenario
            samples = read(directory / "final.wav")
            pressure = read(directory / "stems" / "pre-mastering.wav")
            report[scenario][variant] = {
                "last_second": measures(samples[-RATE:]),
                "pressure": measures(pressure[-RATE:]),
                "pressure_peak": float(np.max(np.abs(pressure))),
                "clipped_samples": int(np.count_nonzero(np.abs(samples) >= 1)),
                "physics_identical": (directory / "trace.csv").read_bytes() == (
                    ROOT / "standard" / scenario / "trace.csv").read_bytes(),
            }
            if scenario == "v8-rapid-rev":
                def rms_db(values, start, end):
                    return float(10 * np.log10(np.mean(values[round(start * RATE):round(end * RATE)] ** 2)))
                report[scenario][variant]["gas_on_minus_lift_db"] = rms_db(samples, 1.5, 1.8) - rms_db(samples, 2, 2.5)
                report[scenario][variant]["pressure_on_minus_lift_db"] = rms_db(pressure, 1.5, 1.8) - rms_db(pressure, 2, 2.5)
            clips.append(samples)
        match_and_write(ROOT / "listening" / scenario, selected, clips)
        if scenario in TEMPERATURES:
            direct = read(ROOT / "direct" / scenario / "stems" / "raw-exhaust.wav")[-RATE:]
            model = read(ROOT / "waveguide-thermal" / scenario / "stems" / "raw-exhaust.wav")[-RATE:]
            report[scenario]["overlap"] = phase_comparison(direct, model)
            report[scenario]["overlap_alignment"] = alignment(report[scenario]["overlap"])
    (ROOT / "metrics.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    for scenario, entries in report.items():
        print(scenario)
        for variant, data in entries.items():
            if variant.startswith("overlap"):
                print("500-800 Hz", variant, data)
                continue
            m = data["last_second"]
            print(variant, "crest", round(m["crest_db"], 2), "peak Hz", m["dominant_hz"],
                  "dominant %", round(m["dominant_24hz_pct"], 2),
                  "1-4k dB", round(m["bands_db"]["1000-4000"], 2),
                  "4-8k dB", round(m["bands_db"]["4000-8000"], 2),
                  "raw peak", round(data["pressure_peak"], 3),
                  "trace equal", data["physics_identical"])


if __name__ == "__main__":
    main()
