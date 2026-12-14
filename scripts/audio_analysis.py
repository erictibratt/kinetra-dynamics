#!/usr/bin/env python3
"""Waveform, spectrum, spectrogram and crank-angle diagnostics for PCM WAV."""

import argparse
import array
import bisect
import cmath
import csv
import html
import json
import math
import pathlib
import statistics
import sys
import wave


def read_wav(path, begin=0.0, end=None):
    with wave.open(str(path), "rb") as wav:
        rate = wav.getframerate()
        channels = wav.getnchannels()
        if wav.getsampwidth() != 2 or channels not in (1, 2):
            raise ValueError(f"{path} requires mono or stereo 16-bit PCM")
        first = round(rate * begin)
        stop = wav.getnframes() if end is None else min(wav.getnframes(), round(rate * end))
        if not 0 <= first < stop:
            raise ValueError(f"empty time range in {path}")
        wav.setpos(first)
        samples = array.array("h", wav.readframes(stop - first))
        if sys.byteorder != "little":
            samples.byteswap()
    gain = 1.0 / 32768
    left = [value * gain for value in samples[::channels]]
    right = [value * gain for value in samples[1::channels]] if channels == 2 else left
    return rate, left, right


def db(value):
    return 20 * math.log10(max(1e-8, value))


def rms(values):
    return math.sqrt(sum(x * x for x in values) / len(values))


def fft(samples):
    n = len(samples)
    if n < 2 or n & (n - 1):
        raise ValueError("FFT length must be a power of two")
    values = list(samples)
    j = 0
    for i in range(1, n):
        bit = n // 2
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            values[i], values[j] = values[j], values[i]
    span = 2
    while span <= n:
        half = span // 2
        roots = [cmath.rect(1, -2 * math.pi * i / span) for i in range(half)]
        for offset in range(0, n, span):
            for i, root in enumerate(roots):
                a = values[offset + i]
                b = root * values[offset + i + half]
                values[offset + i] = a + b
                values[offset + i + half] = a - b
        span *= 2
    return values


def spectrum(samples):
    n = len(samples)
    taper = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    transformed = fft([x * w for x, w in zip(samples, taper)])
    gain = 2 / sum(taper)
    return [abs(x) * gain for x in transformed[: n // 2 + 1]]


def spectrogram(mono, n=2048, maximum_columns=160):
    if len(mono) <= n:
        return [spectrum(mono + [0.0] * (n - len(mono)))]
    stride = max(n // 4, math.ceil((len(mono) - n) / (maximum_columns - 1)))
    return [spectrum(mono[i:i + n]) for i in range(0, len(mono) - n + 1, stride)]


def bands(amplitudes, rate):
    bin_hz = rate / (2 * (len(amplitudes) - 1))
    ranges = [(20, 80), (80, 250), (250, 1000), (1000, 4000), (4000, 10000), (10000, 20000)]
    return {f"{a}-{b}_hz": db(math.sqrt(sum(v * v for j, v in enumerate(amplitudes)
                                             if a <= j * bin_hz < b) / 3))
            for a, b in ranges}


def sample_at(values, position):
    i = math.floor(position)
    if i < 0 or i + 1 >= len(values):
        return 0.0
    fraction = position - i
    return (1 - fraction) * values[i] + fraction * values[i + 1]


def engine_orders(trace, mono, rate, begin, end, samples_per_turn=128):
    times, angles = [], []
    with trace.open(newline="", encoding="utf-8-sig") as file:
        rows = csv.DictReader(file)
        if "crank_deg" not in (rows.fieldnames or []):
            return None
        prior, unwrapped = None, 0
        for row in rows:
            angle = float(row["crank_deg"])
            if prior is not None:
                delta = (angle - prior + 360) % 720 - 360
                unwrapped += max(0, delta)
            prior = angle
            t = float(row["time_s"])
            if begin <= t <= end and (not angles or unwrapped > angles[-1]):
                angles.append(unwrapped)
                times.append(t)
    if not angles or angles[-1] - angles[0] < 720:
        return {"cycles": 0}
    spacing = 360 / samples_per_turn
    first = math.ceil(angles[0] / 720) * 720
    count = int((angles[-1] - first) / 720)
    if count < 1:
        return {"cycles": 0}
    order_samples = []
    for i in range(count * 2 * samples_per_turn):
        angle = first + i * spacing
        j = bisect.bisect_right(angles, angle)
        mix = (angle - angles[j - 1]) / (angles[j] - angles[j - 1])
        time = times[j - 1] + mix * (times[j] - times[j - 1])
        order_samples.append(sample_at(mono, (time - begin) * rate))
    cycle_length = 2 * samples_per_turn
    cycle_levels = [rms(order_samples[i:i + cycle_length])
                    for i in range(0, len(order_samples), cycle_length)]
    # Each window spans exactly 720 crank degrees. A Hann taper here would spread
    # a pure firing harmonic into the neighboring half orders at about -6 dB.
    cycles = [fft(order_samples[i:i + cycle_length])
              for i in range(0, len(order_samples), cycle_length)]
    levels = {str(i / 2): db(2 / cycle_length * math.sqrt(statistics.fmean(abs(cycle[i]) ** 2 for cycle in cycles)))
              for i in range(1, 49)}
    return {"cycles": count, "cycle_rms_cv": statistics.pstdev(cycle_levels) / max(1e-8, statistics.fmean(cycle_levels)),
            "harmonic_order_dbfs": levels}


def svg_report(path, title, mono, rate, columns, averages):
    width = 1050
    chart_w = 912
    left = 95
    elements = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="735" viewBox="0 0 {width} 735">',
                '<rect width="1050" height="735" fill="#121a25"/>',
                '<style>text{font-family:Segoe UI,Arial;fill:#dce7f0;font-size:13px}.axis{stroke:#3a4d5f}</style>',
                f'<text x="42" y="46" style="font-size:23px">{html.escape(title)}</text>']

    def line(x1, y1, x2, y2):
        elements.append(f'<path class="axis" d="M{x1:.2f} {y1:.2f}L{x2:.2f} {y2:.2f}"/>')

    def label(x, y, value, anchor="start"):
        elements.append(f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="{anchor}">{html.escape(value)}</text>')

    def polyline(points, color):
        coords = " ".join(f"{x:.2f},{y:.2f}" for x, y in points)
        elements.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="1.5"/>')

    duration = len(mono) / rate
    for y, name, size in [(80, "Waveform", 142), (284, "Spectrogram", 184), (546, "Mean magnitude spectrum", 146)]:
        label(42, y - 11, name)
        line(left, y, left, y + size)
        line(left, y + size, left + chart_w, y + size)
    line(left, 151, left + chart_w, 151)
    count = min(chart_w, len(mono))
    for j in range(count):
        block = mono[len(mono)*j//count:len(mono)*(j+1)//count]
        x = left + chart_w * j / count
        elements.append(f'<path stroke="#68e7d2" d="M{x:.2f} {151-70*max(block):.2f}V{151-70*min(block):.2f}"/>')
    for i in range(5):
        x = left + chart_w * i / 4
        label(x, 245, f"{duration*i/4:.2f} s", "middle")
        label(x, 490, f"{duration*i/4:.2f} s", "middle")
    rows = 64
    for c, column in enumerate(columns):
        for row in range(rows):
            first = (len(column) - 1) * row // rows
            last = (len(column) - 1) * (row + 1) // rows
            strength = max(column[first:last+1])
            value = max(0, min(1, (db(strength) + 100) / 75))
            r = int(20 + 225 * value ** 2.4)
            g = int(28 + 193 * value)
            b = int(55 + 150 * value ** 0.6 - 120 * value ** 3)
            x = left + chart_w * c / len(columns)
            y = 468 - 184 * (row + 1) / rows
            elements.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{chart_w/len(columns)+0.2:.2f}" '
                            f'height="{184/rows+0.15:.2f}" fill="rgb({r},{g},{b})"/>')
    for i in range(5):
        label(left - 9, 472 - 46 * i, f"{rate*i/8000:g} kHz", "end")
    for val in (-100, -75, -50, -25, 0):
        y = 692 - 146 * (val + 100) / 100
        label(left - 8, y + 4, str(val), "end")
        line(left, y, left + chart_w, y)
    polyline(((left + chart_w * j / (len(averages)-1), 692 - 146 * max(0, (100+db(v))/100))
              for j, v in enumerate(averages)), "#78b2fc")
    for i in range(5):
        label(left + chart_w*i/4, 717, f"{rate*i/8000:g} kHz", "middle")
    elements.append("</svg>")
    path.write_text("\n".join(elements), encoding="utf-8")


def analyze(path, begin, end, trace, svg=None):
    rate, left, right = read_wav(path, begin, end)
    mono = [(a + b) * 0.5 for a, b in zip(left, right)]
    combined_rms = math.sqrt((rms(left)**2 + rms(right)**2) * 0.5)
    peak = max(max(map(abs, left)), max(map(abs, right)))
    columns = spectrogram(mono)
    average = [math.sqrt(statistics.fmean(v * v for v in column)) for column in zip(*columns)]
    finest = rate / (2 * (len(average) - 1))
    peaks = sorted((average[i], i * finest) for i in range(1, len(average) - 1)
                   if average[i - 1] < average[i] >= average[i + 1])[-8:][::-1]
    levels = [rms(mono[i:i+rate//10]) for i in range(0, len(mono), rate//10)]
    total = max(1e-16, sum(x*x for x in average))
    report = {
        "sample_rate_hz": rate,
        "frames": len(mono),
        "duration_s": len(mono) / rate,
        "stereo_rms_dbfs": db(combined_rms),
        "mono_rms_dbfs": db(rms(mono)),
        "peak_dbfs": db(peak),
        "crest_db": db(peak) - db(combined_rms),
        "clipped_frames": sum(abs(a) >= 32767/32768 or abs(b) >= 32767/32768 for a,b in zip(left,right)),
        "quietest_100ms_rms_dbfs": db(min(levels)),
        "top_nyquist_octave_power_fraction": sum(a*a for a in average[len(average)//2:]) / total,
        "strongest_fft_peaks": [{"hz": h, "dbfs": db(a)} for a,h in peaks],
        "band_levels_dbfs": bands(average, rate),
    }
    if trace:
        start = round(rate * begin) / rate
        orders = engine_orders(trace, mono, rate, start, start + len(mono) / rate)
        if orders is not None:
            report["orders"] = orders
    if svg:
        svg_report(svg, path.stem, mono, rate, columns, average)
    return report


def dyno_window(trace, begin, end):
    fields = ("rpm", "brake_nm")
    with trace.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        if not {"time_s", *fields}.issubset(reader.fieldnames or []):
            raise ValueError(f"{trace} requires time_s, rpm and brake_nm columns")
        rows = [(float(row["time_s"]), *(float(row[key]) for key in fields))
                for row in reader]
    times = [row[0] for row in rows]
    if not times or not times[0] <= begin < end <= times[-1]:
        raise ValueError(f"telemetry in {trace} does not cover the audio window")
    if (any(not math.isfinite(value) for row in rows for value in row)
            or any(a >= b for a, b in zip(times, times[1:]))):
        raise ValueError(f"invalid telemetry in {trace}")

    def at(time):
        i = bisect.bisect_left(times, time)
        if times[i] == time:
            return rows[i]
        before, after = rows[i-1], rows[i]
        fraction = (time - before[0]) / (after[0] - before[0])
        return (time, *(a + fraction * (b - a) for a, b in zip(before[1:], after[1:])))

    window = [at(begin), *rows[bisect.bisect_right(times, begin):bisect.bisect_left(times, end)], at(end)]
    stats = {"begin_s": begin, "end_s": end}
    for column, key in enumerate(fields, 1):
        values = [row[column] for row in window]
        mean = math.fsum((a[column] + b[column]) * (b[0] - a[0]) / 2
                         for a, b in zip(window, window[1:])) / (end - begin)
        stats[key] = {"mean": mean, "minimum": min(values), "maximum": max(values)}
    return stats


def write_matched_audio(directory, candidates):
    originals = {path.resolve() for _, path, _, _ in candidates}
    if any((directory / name).resolve() in originals for name, _, _, _ in candidates):
        raise ValueError("listening output would overwrite a source recording")
    clips = []
    for name, path, begin, end in candidates:
        rate, left, right = read_wav(path, begin, end)
        mono = [(a + b) * 0.5 for a, b in zip(left, right)]
        fade = min(round(rate * 0.01), len(mono) // 2)
        for i in range(fade):
            taper = 0.5 - 0.5 * math.cos(math.pi * i / fade)
            mono[i] *= taper
            mono[-1-i] *= taper
        level = rms(mono)
        if level < 1 / 32768:
            raise ValueError(f"insufficient signal for level matching in {path}")
        clips.append((name, rate, mono, level, max(map(abs, mono))))
    # Attenuate only and keep every exported peak at or below -1 dBFS.
    target = min(min(level, level * 10**(-1/20) / peak) for _, _, _, level, peak in clips)
    directory.mkdir(parents=True, exist_ok=True)
    gains = {}
    for name, rate, mono, level, _ in clips:
        gain = target / level
        samples = array.array("h", (round(value * gain * 32768) for value in mono))
        if sys.byteorder != "little":
            samples.byteswap()
        with wave.open(str(directory / name), "wb") as output:
            output.setparams((1, 2, rate, 0, "NONE", "not compressed"))
            output.writeframes(samples.tobytes())
        gains[name] = db(gain)
    return {"target_mono_rms_dbfs": db(target), "gain_db": gains}


def transfer_report(source, output, begin, end):
    sr, left, right = read_wav(source, begin, end)
    tr, a, b = read_wav(output, begin, end)
    if sr != tr:
        raise ValueError("transfer analysis requires equal sample rates")
    n, stride = 4096, 2048
    weight = [0.5-0.5*math.cos(2*math.pi*i/(n-1)) for i in range(n)]
    auto_in = [0.0] * (n // 2 + 1)
    auto_out = [0.0] * len(auto_in)
    cross = [0j] * len(auto_in)
    limit = min(len(a), len(left))
    if limit < n:
        raise ValueError("transfer analysis requires at least 4096 aligned samples")
    for start in range(0, limit-n+1, stride):
        x = fft([(left[start+i]+right[start+i])*0.5*weight[i] for i in range(n)])
        y = fft([(a[start+i]+b[start+i])*0.5*weight[i] for i in range(n)])
        for i in range(len(auto_in)):
            auto_in[i] += abs(x[i])**2
            auto_out[i] += abs(y[i])**2
            cross[i] += x[i].conjugate()*y[i]
    peak = max(auto_in)
    return [{"hz": i*sr/n, "gain_db": db(abs(cross[i]/auto_in[i])),
             "phase_deg": math.degrees(cmath.phase(cross[i])),
             "coherence": min(1.0, abs(cross[i])**2/max(1e-20, auto_in[i]*auto_out[i]))}
            for i in range(len(auto_in)) if auto_in[i] > max(1e-16, peak*1e-7)]


def compare_alias(primary, oversampled, begin, end):
    a_rate, a_l, a_r = read_wav(primary, begin, end)
    b_rate, b_l, b_r = read_wav(oversampled, begin, end)
    if b_rate != 2*a_rate:
        raise ValueError("alias comparison expects a reference at twice the primary sample rate")
    a = [(x+y)*0.5 for x,y in zip(a_l,a_r)]
    b = [(x+y)*0.5 for x,y in zip(b_l,b_r)]
    half = 40
    cutoff = 0.21
    taps = [(2*cutoff if i == 0 else math.sin(2*math.pi*cutoff*i)/(math.pi*i))
            * (0.42+0.5*math.cos(math.pi*i/half)+0.08*math.cos(2*math.pi*i/half)) for i in range(-half,half+1)]
    scale = sum(taps)
    count = min(len(a), (len(b)-half)//2) - 60
    if count < 256:
        raise ValueError("alias comparison requires more audio samples")
    down = [sum(tap*b[2*i+j-half] for j,tap in enumerate(taps))/scale for i in range(60,count+1)]
    chosen = (float("inf"), 0, 1.0)
    for shift in range(-20,21):
        segment = a[60+shift:count+shift+1]
        gain = sum(x*y for x,y in zip(segment,down))/max(1e-12,sum(x*x for x in down))
        error = rms([x-gain*y for x,y in zip(segment,down)])
        chosen = min(chosen,(error,shift,gain))
    return {"residual_dbfs": db(chosen[0]), "offset_samples": chosen[1], "reference_gain": chosen[2],
            "reference_rms_dbfs": db(rms(down))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav", type=pathlib.Path)
    parser.add_argument("--trace", type=pathlib.Path)
    parser.add_argument("--begin", type=float, default=0.0)
    parser.add_argument("--end", type=float)
    parser.add_argument("--json", type=pathlib.Path)
    parser.add_argument("--svg", type=pathlib.Path)
    parser.add_argument("--reference", type=pathlib.Path, help="Comparable PCM recording")
    parser.add_argument("--reference-begin", type=float, help="Reference window start; defaults to --begin")
    parser.add_argument("--reference-end", type=float, help="Reference window end; defaults to --end")
    parser.add_argument("--reference-trace", type=pathlib.Path,
                        help="CSV with time_s, rpm, brake_nm and optional crank_deg")
    parser.add_argument("--matched-audio", type=pathlib.Path, help="Directory for the mono listening pair")
    parser.add_argument("--oversampled", type=pathlib.Path, help="Same scenario recorded at twice the sample rate")
    parser.add_argument("--transfer-input", type=pathlib.Path, help="Synchronized excitation WAV")
    args = parser.parse_args()
    if args.reference is None and any(value is not None for value in (
            args.reference_begin, args.reference_end, args.reference_trace, args.matched_audio)):
        parser.error("comparison options require --reference")
    if args.reference_trace and not args.trace:
        parser.error("--reference-trace requires --trace for the primary recording")
    result = analyze(args.wav, args.begin, args.end, args.trace, args.svg)
    if args.reference:
        ref_begin = args.begin if args.reference_begin is None else args.reference_begin
        ref_end = args.end if args.reference_end is None else args.reference_end
        reference = analyze(args.reference, ref_begin, ref_end, args.reference_trace)
        gain = result["mono_rms_dbfs"] - reference["mono_rms_dbfs"]
        comparison = {
            "reference_gain_to_match_db": gain,
            "rms_matched_band_delta_db": {key: value-reference["band_levels_dbfs"][key]-gain
                                         for key, value in result["band_levels_dbfs"].items()},
            "reference": reference,
        }
        result["comparison"] = comparison
        primary_orders = result.get("orders", {}).get("harmonic_order_dbfs", {})
        reference_orders = reference.get("orders", {}).get("harmonic_order_dbfs", {})
        if primary_orders and reference_orders:
            comparison["rms_matched_order_delta_db"] = {
                key: value - reference_orders[key] - gain for key, value in primary_orders.items()}
        if args.reference_trace:
            def window(report, begin):
                start = round(report["sample_rate_hz"] * begin) / report["sample_rate_hz"]
                return start, start + report["duration_s"]

            primary_dyno = dyno_window(args.trace, *window(result, args.begin))
            reference_dyno = dyno_window(args.reference_trace, *window(reference, ref_begin))
            comparison["dyno"] = {"primary": primary_dyno, "reference": reference_dyno,
                                  "mean_delta": {key: primary_dyno[key]["mean"] - reference_dyno[key]["mean"]
                                                 for key in ("rpm", "brake_nm")}}
        if args.matched_audio:
            comparison["matched_audio"] = write_matched_audio(args.matched_audio, (
                ("primary.wav", args.wav, args.begin, args.end),
                ("reference.wav", args.reference, ref_begin, ref_end),
            ))
    if args.oversampled:
        result["oversampled_comparison"] = compare_alias(args.wav,args.oversampled,args.begin,args.end)
    if args.transfer_input:
        result["transfer"] = transfer_report(args.transfer_input,args.wav,args.begin,args.end)
    serialized = json.dumps(result, indent=2) + "\n"
    if args.json:
        args.json.write_text(serialized, encoding="utf-8")
    else:
        print(serialized, end="")


if __name__ == "__main__":
    main()
