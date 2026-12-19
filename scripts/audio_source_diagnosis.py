"""Compare V8 accepted CFD fluxes and audio stems over the final second.

Run from the repo root after the captures in AUDIO_SOURCE_DIAGNOSIS.md.
Requires NumPy and SciPy. All band energies are relative to AC energy in
the same signal, except same-unit flux transfer and absolute RMS columns.
"""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import welch


FS = 48000
ROOT = Path("captures/audio-source-diagnosis")
PREVIOUS = Path("captures/audio-physical-step6")
BANDS = [(20, 100), (100, 250), (250, 500), (500, 1000),
         (1000, 4000), (4000, 8000), (8000, 20000)]


def db_power(value):
    return float(10 * np.log10(max(value, 1e-30)))


def trace_columns(path, names):
    with path.open() as stream:
        header = stream.readline().strip().split(",")
        return np.loadtxt(stream, delimiter=",", usecols=[header.index(n) for n in names])


def wav(path, start, end):
    rate, values = wavfile.read(path)
    if rate != FS or values.dtype.kind != "f":
        raise ValueError(f"Expected {FS} Hz float WAV: {path}")
    return values[round(start * FS):round(end * FS)].astype(float)


def phase_cycles(time, crank):
    return np.unwrap(crank * (2 * np.pi / 720)) / (2 * np.pi)


def metrics(values, cycle):
    values = np.reshape(values, (len(values), -1))
    ac = values - values.mean(axis=0)
    power = np.mean(ac ** 2)
    frequency, density = welch(ac, FS, nperseg=FS // 4, axis=0)
    density = density.mean(axis=1)
    start_cycle = int(np.ceil(cycle[0]))
    end_cycle = int(np.floor(cycle[-1]))
    count = end_cycle - start_cycle
    phase = start_cycle + np.arange(count * 4096) / 4096
    # Samples at equal crank phase remove RPM drift from order measurements.
    ordered = np.stack([np.interp(phase, cycle, channel) for channel in ac.T], axis=-1)
    ordered = ordered.reshape(count, 4096, -1)
    ordered -= ordered.mean(axis=1, keepdims=True)
    spectrum = np.fft.rfft(ordered, axis=1)
    spectrum_power = np.abs(spectrum) ** 2
    spectrum_power[:, 1:-1] *= 2
    harmonic = spectrum[:, 8, :].mean(axis=0)
    result = {
        "rms_ac": float(np.sqrt(power)),
        "crest_db": db_power(np.max(np.abs(ac)) ** 2 / power),
        "dominant_hz": float(frequency[np.argmax(density)]),
        "dominant_24hz_pct": float(100 * density[np.abs(frequency - frequency[np.argmax(density)]) <= 12].sum() / density.sum()),
        "order4_pct": float(100 * spectrum_power[:, 8, :].sum() / spectrum_power.sum()),
        "order4_phase_deg": np.angle(harmonic, deg=True).tolist(),
        "cycle_mean_energy_pct": float(100 * np.mean(ordered.mean(axis=0) ** 2) / np.mean(ordered ** 2)),
        "cycles": count,
        "bands_db": {},
        "band_rms": {},
    }
    for low, high in BANDS:
        key = f"{low}-{high}"
        band = density[(frequency >= low) & (frequency < high)].sum()
        result["bands_db"][key] = db_power(band / density.sum())
        result["band_rms"][key] = float(np.sqrt(band * (frequency[1] - frequency[0])))
    return result


def pulse_variation(time, lift, flow, pressure):
    starts = np.flatnonzero((lift[1:] > 0) & (lift[:-1] <= 0)) + 1
    ends = np.flatnonzero((lift[1:] <= 0) & (lift[:-1] > 0)) + 1
    mass, peaks = [], []
    for start in starts:
        end = ends[ends > start]
        if not len(end):
            continue
        stop = end[0] + 1
        mass.append(np.trapezoid(flow[start - 1:stop], time[start - 1:stop]))
        peaks.append(flow[start:stop].max())
    pressure_peaks = [pressure[a:b].max() for a, b in zip(starts[:-1], starts[1:])]
    return {
        "events": len(mass),
        "mass_mean_kg": float(np.mean(mass)),
        "mass_cv_pct": float(100 * np.std(mass) / np.mean(mass)),
        "peak_cv_pct": float(100 * np.std(peaks) / np.mean(peaks)),
        "pressure_peak_cv_pct": float(100 * np.std(pressure_peaks) / np.mean(pressure_peaks)),
        "pressure_at_open_cv_pct": float(100 * np.std(pressure[starts]) / np.mean(pressure[starts])),
    }


def run_scenario(name, end):
    start = end - 1
    times = np.arange(round(start * FS), round(end * FS)) / FS
    source_dir = ROOT / "path20" / name
    names = ["time_s", "rpm", "crank_deg"]
    for cylinder in range(8):
        names += [f"cyl{cylinder}_pa", f"exhaust{cylinder}_lift_m",
                  f"exhaust{cylinder}_kg_s", f"runner{cylinder}_in_gauge_pa",
                  f"runner{cylinder}_out_kg_s"]
    for bank in range(2):
        names += [f"collector{bank}_pa", f"tail{bank}_in_kg_s",
                  f"outlet{bank}_kg_s", f"outlet{bank}_m3_s"]
    data = trace_columns(source_dir / "acoustic.csv", names)
    data = data[(data[:, 0] >= start - 0.001) & (data[:, 0] <= end)]
    columns = dict(zip(names, data.T))
    t = columns["time_s"]
    cycle = np.interp(times, t, phase_cycles(t, columns["crank_deg"]))
    bank_ids = json.loads(Path("configs/v8.json").read_text())["banks"]
    resampled = {key: np.interp(times, t, value) for key, value in columns.items()}

    def cylinder_columns(template):
        return np.column_stack([resampled[template.format(c)] for c in range(8)])

    def sum_banks(values):
        return np.column_stack([values[:, np.array(bank_ids) == b].sum(axis=1) for b in range(2)])

    def bank_columns(template):
        return np.column_stack([resampled[template.format(b)] for b in range(2)])

    valve = cylinder_columns("exhaust{}_kg_s")
    runner = cylinder_columns("runner{}_out_kg_s")
    signals = {
        "cylinder-pressure": cylinder_columns("cyl{}_pa"),
        "valve-single": valve,
        "valve-bank-sum": sum_banks(valve),
        "runner-in-pressure": cylinder_columns("runner{}_in_gauge_pa"),
        "runner-out-single": runner,
        "runner-out-bank-sum": sum_banks(runner),
        "collector-pressure": bank_columns("collector{}_pa"),
        "tail-in-mass-flow": bank_columns("tail{}_in_kg_s"),
        "tail-out-mass-flow": bank_columns("outlet{}_kg_s"),
        "tail-out-volume-flow": bank_columns("outlet{}_m3_s"),
    }
    result = {
        "rpm_mean": float(resampled["rpm"].mean()),
        "path": {name: metrics(values, cycle) for name, values in signals.items()},
        "pulse_variation": [],
        "audio": {},
        "mesh": {},
    }
    for c in range(8):
        inside = (t >= start) & (t <= end)
        result["pulse_variation"].append(pulse_variation(
            t[inside], columns[f"exhaust{c}_lift_m"][inside], columns[f"exhaust{c}_kg_s"][inside],
            columns[f"cyl{c}_pa"][inside]))
    for variant in ["standard", "monopole4500"]:
        directory = PREVIOUS / variant / f"v8-{name}" / "stems"
        result["audio"][variant] = {}
        for stage in ["raw-exhaust", "input-filtered", "pre-ir", "post-ir", "pre-mastering",
                      "post-mastering", "base-mix", "final-mix"]:
            values = wav(directory / f"{stage}.wav", start, end)
            entry = metrics(values, cycle)
            entry["mono_order4_pct"] = metrics(values.mean(axis=1), cycle)["order4_pct"]
            result["audio"][variant][stage] = entry
    for dx, directory in [(20, PREVIOUS / "monopole4500" / f"v8-{name}"),
                          (10, PREVIOUS / "monopole4500-mesh10" / f"v8-{name}"),
                          (5, ROOT / "mesh5" / name)]:
        trace = trace_columns(directory / "trace.csv", ["time_s", "rpm", "crank_deg"])
        mesh_cycle = np.interp(times, trace[:, 0], phase_cycles(trace[:, 0], trace[:, 2]))
        entries = {"rpm_mean": float(np.interp(times, trace[:, 0], trace[:, 1]).mean())}
        for stage in ["outlet-mass-flow", "outlet-volume-flow", "pre-mastering", "final-mix"]:
            entries[stage] = metrics(wav(directory / "stems" / f"{stage}.wav", start, end), mesh_cycle)
        result["mesh"][str(dx)] = entries
    result["mastering"] = {}
    for label, path in [
        ("legacy-notches", PREVIOUS / "monopole4500" / f"v8-{name}" / "final.wav"),
        ("legacy-no-notches", ROOT / "mastering" / f"{name}-no-notch.wav"),
        ("fixed-no-notches", PREVIOUS / "monopole-fixed" / f"v8-{name}.wav"),
    ]:
        result["mastering"][label] = metrics(wav(path, start, end), cycle)
    for file in ("trace.csv", "final.wav"):
        previous = PREVIOUS / "monopole4500" / f"v8-{name}" / file
        current = source_dir / file
        result[f"{file}_identical"] = hashlib.sha256(previous.read_bytes()).digest() == hashlib.sha256(current.read_bytes()).digest()
    return result


def listening_comparison(name, start, end):
    """Stereo A/B/C: standard, direct outlet dx=20 mm, direct outlet dx=5 mm."""
    clips = []
    for folder in (PREVIOUS / "standard" / f"v8-{name}",
                   PREVIOUS / "monopole4500" / f"v8-{name}", ROOT / "mesh5" / name):
        samples = wav(folder / "final.wav", start, end)
        samples /= np.sqrt(np.mean(samples ** 2))
        fade = np.linspace(0, 1, 480)[:, None]
        samples[:480] *= fade
        samples[-480:] *= fade[::-1]
        clips.append(samples)
    silence = np.zeros((FS // 4, 2))
    combined = np.concatenate([clips[0], silence, clips[1], silence, clips[2]])
    combined *= 0.85 / np.max(np.abs(combined))
    # Quantize only after matching in float, with deterministic TPDF dither.
    rng = np.random.default_rng(42)
    dither = rng.random(combined.shape) - rng.random(combined.shape)
    wavfile.write(ROOT / f"{name}-abc.wav", FS,
                  np.rint(combined * 32767 + dither).astype(np.int16))


def main():
    results = {name: run_scenario(name, end) for name, end in [("warm-idle", 6), ("hold4000", 3.5)]}
    listening_comparison("warm-idle", 4, 6)
    listening_comparison("hold4000", 2, 3.5)
    (ROOT / "metrics.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    with (ROOT / "signal-metrics.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["scenario", "chain", "signal", "rms_ac", "crest_db", "order4_pct",
                         "dominant_hz", "dominant_24hz_pct", "1-4k_db", "4-8k_db"])
        for scenario, measurements in results.items():
            groups = {"path": measurements["path"], "mastering": measurements["mastering"],
                      **measurements["audio"]}
            groups.update({f"mesh-{dx}": {key: value for key, value in stages.items() if isinstance(value, dict)}
                           for dx, stages in measurements["mesh"].items()})
            for group, signals in groups.items():
                for signal, m in signals.items():
                    writer.writerow([scenario, group, signal, m["rms_ac"], m["crest_db"], m["order4_pct"],
                                     m["dominant_hz"], m["dominant_24hz_pct"],
                                     m["bands_db"]["1000-4000"], m["bands_db"]["4000-8000"]])


if __name__ == "__main__":
    main()
