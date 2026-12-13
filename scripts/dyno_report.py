#!/usr/bin/env python3
"""Bin a loaded engine sweep by measured RPM and report rated-point errors."""

import argparse
import csv
import json
import pathlib
import statistics


def mean(rows, key):
    return statistics.fmean(float(row[key]) for row in rows)


def evaluate(trace, pedal_minimum, step):
    groups = {}
    with trace.open(newline="") as stream:
        for row in csv.DictReader(stream):
            rpm = float(row["rpm"])
            pedal = float(row.get("pedal", row["throttle"]))
            if rpm < 1000 or pedal < pedal_minimum or int(row["limiter"]):
                continue
            bucket = round(rpm / step) * step
            groups.setdefault(bucket, []).append(row)
    points = []
    for bucket, rows in sorted(groups.items()):
        if len(rows) < 40:
            continue
        watts = mean(rows, "power_w")
        elapsed = float(rows[-1]["time_s"]) - float(rows[0]["time_s"])
        fuel = float(rows[-1]["fuel_kg"]) - float(rows[0]["fuel_kg"])
        contiguous = elapsed <= 0.00026 * len(rows)
        points.append({"band_rpm": bucket, "mean_rpm": mean(rows, "rpm"),
                       "torque_nm": mean(rows, "shaft_nm"), "power_kw": watts / 1000,
                       "manifold_kpa": mean(rows, "plenum_pa") / 1000,
                       "collector_k": mean(rows, "collector_k"), "peak_cylinder_bar": max(float(r["cyl1_pa"]) for r in rows) / 1e5,
                       "bsfc_g_kwh": fuel / elapsed * 3.6e9 / watts if contiguous and elapsed > 0 and watts > 0 else None,
                       "samples": len(rows)})
    if not points:
        raise ValueError("the trace contains no RPM bands meeting the pedal and sample thresholds")
    return points


def plot(points, path):
    width, height = 1000, 550
    left, top, chart_width, chart_height = 85, 100, 810, 375
    max_rpm = max(point["band_rpm"] for point in points) + 500
    max_torque = max(500, max(point["torque_nm"] for point in points) * 1.1)
    max_power = max(350, max(point["power_kw"] for point in points) * 1.1)
    items = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">',
             f'<rect width="{width}" height="{height}" fill="#151e2a"/>',
             '<g font-family="Segoe UI,Arial" fill="#dce8f0" font-size="14">',
             '<text x="45" y="46" font-size="25">Kinetra Dynamics | Loaded engine sweep</text>',
             '<text x="45" y="73" fill="#68e7d2">Torque (N·m)</text><text x="170" y="73" fill="#78b2fc">Power (kW)</text>']
    for i in range(6):
        x = left + chart_width*i/5
        y = top + chart_height*i/5
        items.append(f'<path d="M{x} {top}v{chart_height}M{left} {y}h{chart_width}" stroke="#3b5062"/>')
        items.append(f'<text x="{x}" y="{top+chart_height+26}" text-anchor="middle">{max_rpm*i/5:.0f}</text>')
        items.append(f'<text x="{left-10}" y="{y+4}" text-anchor="end">{max_torque*(1-i/5):.0f}</text>')
        items.append(f'<text x="{left+chart_width+8}" y="{y+4}">{max_power*(1-i/5):.0f}</text>')
    for key, maximum, color in (("torque_nm", max_torque, "#68e7d2"), ("power_kw", max_power, "#78b2fc")):
        coordinates = " ".join(f'{left+chart_width*p["mean_rpm"]/max_rpm:.1f},{top+chart_height*(1-p[key]/maximum):.1f}'
                               for p in points)
        items.append(f'<polyline points="{coordinates}" fill="none" stroke="{color}" stroke-width="2.8"/>')
    items.append(f'<text x="{left+chart_width/2}" y="{height-16}" text-anchor="middle">Measured crank speed (RPM)</text></g></svg>')
    path.write_text("\n".join(items), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=pathlib.Path)
    parser.add_argument("--out", type=pathlib.Path, required=True, help="Output basename for JSON, CSV and SVG")
    parser.add_argument("--min-pedal", type=float, default=0.95)
    parser.add_argument("--bin-rpm", type=int, default=250)
    args = parser.parse_args()
    if not 0 <= args.min_pedal <= 1 or args.bin_rpm < 50:
        parser.error("invalid throttle threshold or RPM bin width")
    points = evaluate(args.trace, args.min_pedal, args.bin_rpm)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.with_suffix(".csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=points[0])
        writer.writeheader()
        writer.writerows(points)
    rated = {}
    for rpm, key, reference in ((4500, "torque_nm", 430), (6000, "torque_nm", 430), (7800, "power_kw", 309)):
        point = min(points, key=lambda x: abs(x["mean_rpm"]-rpm))
        if abs(point["mean_rpm"]-rpm) > args.bin_rpm:
            continue
        rated[str(rpm)] = {"simulated": point[key], "published": reference,
                           "mean_simulated_rpm": point["mean_rpm"],
                           "difference_percent": 100*(point[key]/reference-1)}
    info = {"minimum_pedal": args.min_pedal, "bin_rpm": args.bin_rpm, "early_r8_comparison": rated, "points": points}
    args.out.with_suffix(".json").write_text(json.dumps(info, indent=2)+"\n", encoding="utf-8")
    plot(points, args.out.with_suffix(".svg"))


if __name__ == "__main__":
    main()
