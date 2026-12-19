"""Validate the Phase 1 visual header topology and wheel-pose capture logs."""
import argparse
import json
import math
from pathlib import Path


PRESETS = {
    "v8": (8, 2),
    "v8-single-intake": (8, 2),
    "boxer6": (6, 2),
    "inline4": (4, 1),
    "inline6": (6, 2),
}

# Part descriptors and static engine geometry scale with cylinder count. The
# 8-cylinder bounds are the Phase 0 reference thresholds; the 6- and
# 4-cylinder presets enforce equally tight bounds around their smaller meshes.
VISUAL_PART_MIN = {
    "v8": 100,
    "v8-single-intake": 100,
    "boxer6": 100,
    "inline4": 80,
    "inline6": 100,
}
VISUAL_STATIC_VERTEX_MIN = {
    "v8": 200000,
    "v8-single-intake": 200000,
    "boxer6": 190000,
    "inline4": 140000,
    "inline6": 190000,
}


def read_fields(path):
    return dict(line.split("=", 1) for line in path.read_text(
        encoding="utf-8-sig").splitlines() if "=" in line)


def validate(directory, min_fps):
    config_dir = Path(__file__).resolve().parents[1] / "configs"
    failures = []
    for preset, (primaries, collectors) in PRESETS.items():
        try:
            bmp = directory / (preset + ".bmp")
            with bmp.open("rb") as bitmap:
                if bitmap.read(2) != b"BM" or bmp.stat().st_size <= 54:
                    raise ValueError("invalid bitmap")
            fields = read_fields(directory / (preset + ".txt"))
            config = json.loads((config_dir / (preset + ".json")).read_text())
            radius = 0.5 * config.get("exhaust_diameter_m", 0.039) + 0.0015
            gap = float(fields["visual_header_clearance_m"])
            bend = float(fields["visual_header_min_bend_radius_m"])
            fps = float(fields["fps"])
            center = float(fields["visual_wheel_center_error_m"])
            steer = float(fields["visual_wheel_steer_error_deg"])
            camber = float(fields["visual_wheel_camber_error_deg"])
            if not all(map(math.isfinite, (gap, bend, fps, center, steer, camber))):
                raise ValueError("nonfinite geometry or performance measurement")
            if (fields["error"] or fields["engine_preset"] != preset or
                    int(fields["camera"]) != 3 or float(fields["simulated_s"]) <= 0):
                raise ValueError("failed engine camera capture")
            if (int(fields["window_width"]), int(fields["window_height"])) != (1434, 869):
                raise ValueError("unexpected capture resolution")
            if int(fields["visual_header_primaries"]) != primaries:
                raise ValueError("incorrect primary count")
            if int(fields["visual_header_collectors"]) != collectors:
                raise ValueError("incorrect collector count")
            # Conservative visual packaging thresholds for the shipped presets.
            if gap < 0.002:
                raise ValueError(f"primary surface clearance {gap*1000:.2f} mm < 2 mm")
            if bend < 1.5 * radius:
                raise ValueError(f"minimum bend {bend*1000:.2f} mm < 1.5 tube radii")
            if fps < min_fps:
                raise ValueError(f"{fps:.2f} FPS < {min_fps:g}")
            if not (0 <= center <= 1e-5 and 0 <= steer <= 0.001 and 0 <= camber <= 0.001):
                raise ValueError("wheel pose tolerance failed")
            visual_fields = (
                "visual_part_count", "visual_material_count",
                "visual_static_vertices", "visual_wheel_vertices",
                "visual_tire_vertices", "visual_caliper_vertices",
            )
            present = [name for name in visual_fields if name in fields]
            visual_summary = ""
            if present:
                if len(present) != len(visual_fields):
                    missing = ", ".join(name for name in visual_fields if name not in fields)
                    raise ValueError(f"incomplete visual model log fields (missing {missing})")
                try:
                    part_count = int(fields["visual_part_count"])
                    material_count = int(fields["visual_material_count"])
                    static_vertices = int(fields["visual_static_vertices"])
                    wheel_vertices = int(fields["visual_wheel_vertices"])
                    tire_vertices = int(fields["visual_tire_vertices"])
                    caliper_vertices = int(fields["visual_caliper_vertices"])
                except ValueError as error:
                    raise ValueError(f"invalid visual model log field: {error}") from error
                if part_count < VISUAL_PART_MIN[preset]:
                    raise ValueError(f"visual part count {part_count} < {VISUAL_PART_MIN[preset]}")
                if material_count != 14:
                    raise ValueError(f"visual material count {material_count} != 14")
                if static_vertices <= VISUAL_STATIC_VERTEX_MIN[preset]:
                    raise ValueError(f"visual static vertices {static_vertices} <= "
                                     f"{VISUAL_STATIC_VERTEX_MIN[preset]}")
                if wheel_vertices <= 10000:
                    raise ValueError(f"visual wheel vertices {wheel_vertices} <= 10000")
                if tire_vertices <= 20000:
                    raise ValueError(f"visual tire vertices {tire_vertices} <= 20000")
                if caliper_vertices <= 500:
                    raise ValueError(f"visual caliper vertices {caliper_vertices} <= 500")
                visual_summary = (f", parts {part_count}, materials {material_count}, "
                                  f"static {static_vertices}, wheel {wheel_vertices}, "
                                  f"tire {tire_vertices}, caliper {caliper_vertices}")
            print(f"{preset:16} {primaries}/{collectors} primary/collector, "
                  f"gap {gap*1000:5.2f} mm, bend {bend*1000:5.2f} mm, "
                  f"{fps:5.2f} FPS, physics {fields['physics_factor']}x, "
                  f"audio starvation {fields['audio_underrun_blocks']}{visual_summary}")
        except (OSError, KeyError, ValueError) as error:
            failures.append(f"{preset}: {error}")
    for failure in failures:
        print(failure)
    return int(bool(failures))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--min-fps", type=float, default=55.0)
    args = parser.parse_args()
    if not math.isfinite(args.min_fps) or args.min_fps <= 0:
        parser.error("--min-fps must be positive and finite")
    raise SystemExit(validate(args.directory, args.min_fps))
