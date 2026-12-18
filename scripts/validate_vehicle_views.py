"""Check the pose and capture regression logs from the exposed-car renderer."""

import argparse
import math
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--min-fps", type=float, default=55.0)
    args = parser.parse_args()
    if not math.isfinite(args.min_fps) or args.min_fps <= 0:
        parser.error("--min-fps must be positive and finite")
    cases = ("chase", "front", "orbit", "engine", "turn", "inline6", "boxer6")
    cameras = {"chase": 0, "front": 1, "orbit": 2, "engine": 3,
               "turn": 2, "inline6": 3, "boxer6": 3}
    failures = []
    for case in cases:
        fields = {}
        log = args.directory / f"{case}.txt"
        image = args.directory / f"{case}.bmp"
        if not log.is_file() or not image.is_file():
            failures.append(f"{case}: missing capture or log")
            continue
        for line in log.read_text(encoding="utf-8-sig").splitlines():
            if "=" in line:
                key, value = line.split("=", 1)
                fields[key] = value
        with image.open("rb") as bitmap:
            if bitmap.read(2) != b"BM" or image.stat().st_size <= 54:
                failures.append(f"{case}: invalid bitmap")
                continue
        try:
            simulated = float(fields["simulated_s"])
            fps = float(fields["fps"])
            center = float(fields["visual_wheel_center_error_m"])
            steer = float(fields["visual_wheel_steer_error_deg"])
            camber = float(fields["visual_wheel_camber_error_deg"])
            steering = float(fields["steer_angle_deg"])
            values = (simulated, fps, center, steer, camber, steering)
            if not all(math.isfinite(value) for value in values):
                raise ValueError("nonfinite metric")
            preset = case if case in ("inline6", "boxer6") else "v8"
            if fields["error"] or fields["engine_preset"] != preset or int(fields["camera"]) != cameras[case] or simulated <= 0:
                failures.append(f"{case}: invalid scenario, camera or simulation state")
            if (int(fields["window_width"]), int(fields["window_height"])) != (1434, 869):
                failures.append(f"{case}: capture resolution differs from 1434 x 869")
            if fps < args.min_fps:
                failures.append(f"{case}: {fps:.2f} FPS below {args.min_fps:.2f}")
            if not (0 <= center <= 1e-5 and 0 <= steer <= 0.001 and 0 <= camber <= 0.001):
                failures.append(f"{case}: wheel pose tolerance failed")
            if case == "turn" and abs(steering) < 0.1:
                failures.append("turn: insufficient steering to validate a nonzero pose")
            print(f"{case:8} {fps:5.2f} FPS, center {center:.3g} m, "
                  f"steer error {steer:.3g} deg, camber error {camber:.3g} deg, "
                  f"physics {fields['physics_factor']}x, underruns {fields['audio_underrun_blocks']}")
        except (KeyError, ValueError) as error:
            failures.append(f"{case}: {error}")
    for failure in failures:
        print(failure)
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
