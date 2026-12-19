"""Validate exposed-car renderer captures.

Supports both the legacy seven-view flat capture set (``chase.bmp/.txt`` ...)
and the Phase 6 full capture matrix layout (``matrix/``, ``engine/``,
``layouts/`` and ``quality/`` subdirectories, or a directory containing the
``<preset>-<camera>`` matrix files directly).
"""

import argparse
import math
import struct
from pathlib import Path


PRESETS = ("v8", "v8-single-intake", "boxer6", "inline4", "inline6")
CAMERAS = {"chase": 0, "front": 1, "orbit": 2, "engine": 3}
WINDOW_WIDTH = 1434
WINDOW_HEIGHT = 869
MIN_PHYSICS_FACTOR = 0.97
WHEEL_VERTICES = 30468
TIRE_VERTICES = 23184
MATERIAL_COUNT = 14

# Full-LOD AWD static visual model expectations for the shipped five presets.
FULL_EXPECTED = {
    "v8": {
        "parts": 471, "static": 557964, "primaries": 8, "collectors": 2,
        "clearance": 0.0089956373, "bend": 0.0533535691,
    },
    "v8-single-intake": {
        "parts": 468, "static": 550884, "primaries": 8, "collectors": 2,
        "clearance": 0.0089956373, "bend": 0.0533535691,
    },
    "boxer6": {
        "parts": 441, "static": 496908, "primaries": 6, "collectors": 2,
        "clearance": 0.00434966385, "bend": 0.0552110688,
    },
    "inline4": {
        "parts": 390, "static": 408732, "primaries": 4, "collectors": 1,
        "clearance": 0.0115330666, "bend": 0.0463393594,
    },
    "inline6": {
        "parts": 441, "static": 489324, "primaries": 6, "collectors": 2,
        "clearance": 0.0114318654, "bend": 0.0460835879,
    },
}
LAYOUT_EXPECTED = {
    "awd": {"parts": 471, "static": 557964},
    "rwd": {"parts": 443, "static": 536340},
    "fwd": {"parts": 450, "static": 548700},
}
QUALITY_EXPECTED = {
    "medium": {
        "graphics_quality": "medium", "lod": "reduced",
        "static": 283224, "wheel": 17934, "caliper": 2640,
    },
    "low": {
        "graphics_quality": "low", "lod": "minimal",
        "static": 184854, "wheel": 11904, "caliper": 2004,
    },
}


def read_fields(path):
    return dict(line.split("=", 1) for line in path.read_text(
        encoding="utf-8-sig").splitlines() if "=" in line)


def check_bitmap(path):
    if not path.is_file():
        raise ValueError("missing capture")
    with path.open("rb") as bitmap:
        header = bitmap.read(54)
        if len(header) < 54 or header[:2] != b"BM" or path.stat().st_size <= 54:
            raise ValueError("invalid bitmap")
        width, height = struct.unpack("<ii", header[18:26])
        if width != WINDOW_WIDTH or abs(height) != WINDOW_HEIGHT:
            raise ValueError(
                f"bitmap resolution {width}x{abs(height)} != {WINDOW_WIDTH}x{WINDOW_HEIGHT}")


def validate_case(directory, stem, expected, min_fps, label=None):
    """Validate one capture pair; returns (summary fields, list of failures)."""
    name = label or stem
    failures = []
    bmp = directory / f"{stem}.bmp"
    log = directory / f"{stem}.txt"
    if not bmp.is_file() or not log.is_file():
        return None, [f"{name}: missing capture or log"]
    try:
        check_bitmap(bmp)
    except (OSError, ValueError) as error:
        return None, [f"{name}: {error}"]
    try:
        fields = read_fields(log)
    except OSError as error:
        return None, [f"{name}: cannot read log: {error}"]

    try:
        def require(key):
            if key not in fields:
                raise ValueError(f"missing log field {key}")
            return fields[key]

        simulated = float(require("simulated_s"))
        fps = float(require("fps"))
        physics = float(require("physics_factor"))
        underruns = int(require("audio_underrun_blocks"))
        center = float(require("visual_wheel_center_error_m"))
        steer = float(require("visual_wheel_steer_error_deg"))
        camber = float(require("visual_wheel_camber_error_deg"))
        numbers = (simulated, fps, physics, center, steer, camber)
        if not all(math.isfinite(value) for value in numbers):
            raise ValueError("nonfinite metric")

        if require("error"):
            failures.append(f"{name}: non-empty error={fields['error']}")
        if simulated <= 0:
            failures.append(f"{name}: non-positive simulated_s {simulated}")
        if require("engine_preset") != expected["engine_preset"]:
            failures.append(
                f"{name}: engine_preset={fields['engine_preset']} expected {expected['engine_preset']}")
        if int(require("camera")) != expected["camera"]:
            failures.append(f"{name}: camera={fields['camera']} expected {expected['camera']}")
        if (int(require("window_width")), int(require("window_height"))) != (
                WINDOW_WIDTH, WINDOW_HEIGHT):
            failures.append(f"{name}: capture resolution differs from 1434 x 869")
        if fps < min_fps:
            failures.append(f"{name}: {fps:.2f} FPS below {min_fps:.2f}")
        if physics < MIN_PHYSICS_FACTOR:
            failures.append(
                f"{name}: physics_factor {physics:.4f} below {MIN_PHYSICS_FACTOR:.2f}")
        if underruns != 0:
            failures.append(f"{name}: audio_underrun_blocks {underruns} != 0")
        if not (0 <= center <= 1e-5 and 0 <= steer <= 0.001 and 0 <= camber <= 0.001):
            failures.append(f"{name}: wheel pose tolerance failed")

        lod = expected.get("lod", "full")
        if require("visual_lod") != lod:
            failures.append(f"{name}: visual_lod={fields['visual_lod']} expected {lod}")
        if "driveline_layout" in expected:
            if require("driveline_layout") != expected["driveline_layout"]:
                failures.append(
                    f"{name}: driveline_layout={fields['driveline_layout']} "
                    f"expected {expected['driveline_layout']}")
        if "graphics_quality" in expected:
            if require("graphics_quality") != expected["graphics_quality"]:
                failures.append(
                    f"{name}: graphics_quality={fields['graphics_quality']} "
                    f"expected {expected['graphics_quality']}")

        materials = int(require("visual_material_count"))
        parts = int(require("visual_part_count"))
        static = int(require("visual_static_vertices"))
        wheel = int(require("visual_wheel_vertices"))
        tire = int(require("visual_tire_vertices"))
        caliper = int(require("visual_caliper_vertices"))
        if materials != MATERIAL_COUNT:
            failures.append(f"{name}: material count {materials} != {MATERIAL_COUNT}")
        if parts != expected["parts"]:
            failures.append(f"{name}: part count {parts} != {expected['parts']}")
        if static != expected["static"]:
            failures.append(f"{name}: static vertices {static} != {expected['static']}")
        if wheel != expected.get("wheel", WHEEL_VERTICES):
            failures.append(
                f"{name}: wheel vertices {wheel} != {expected.get('wheel', WHEEL_VERTICES)}")
        if tire != TIRE_VERTICES:
            failures.append(f"{name}: tire vertices {tire} != {TIRE_VERTICES}")
        if caliper != expected.get("caliper", 4488):
            failures.append(
                f"{name}: caliper vertices {caliper} != {expected.get('caliper', 4488)}")

        primaries = int(require("visual_header_primaries"))
        collectors = int(require("visual_header_collectors"))
        clearance = float(require("visual_header_clearance_m"))
        bend = float(require("visual_header_min_bend_radius_m"))
        if primaries != expected["primaries"]:
            failures.append(f"{name}: primaries {primaries} != {expected['primaries']}")
        if collectors != expected["collectors"]:
            failures.append(f"{name}: collectors {collectors} != {expected['collectors']}")
        if not math.isfinite(clearance) or abs(clearance - expected["clearance"]) > 1e-6:
            failures.append(
                f"{name}: header clearance {clearance*1000:.4f} mm != {expected['clearance']*1000:.2f} mm")
        if not math.isfinite(bend) or abs(bend - expected["bend"]) > 1e-6:
            failures.append(
                f"{name}: header bend {bend*1000:.4f} mm != {expected['bend']*1000:.2f} mm")

        summary = {
            "name": name, "fps": fps, "physics": physics, "underruns": underruns,
            "lod": fields["visual_lod"], "parts": parts, "materials": materials,
            "static": static, "primaries": primaries, "collectors": collectors,
            "clearance": clearance, "bend": bend,
        }
        return summary, failures
    except (KeyError, ValueError) as error:
        return None, [f"{name}: {error}"]


def print_summary(summary):
    print(f"{summary['name']:28} {summary['fps']:6.2f} FPS  "
          f"physics {summary['physics']:8.5f}x  starved {summary['underruns']:2d}  "
          f"lod {summary['lod']:<7}  parts {summary['parts']:3d}/{summary['materials']}  "
          f"static {summary['static']:6d}  "
          f"hdr {summary['primaries']}/{summary['collectors']} "
          f"gap {summary['clearance']*1000:5.2f} mm bend {summary['bend']*1000:5.2f} mm")


def preset_expected(preset, camera, **overrides):
    expected = {
        "engine_preset": preset,
        "camera": CAMERAS[camera],
        "lod": "full",
        "driveline_layout": "awd",
        "parts": FULL_EXPECTED[preset]["parts"],
        "static": FULL_EXPECTED[preset]["static"],
        "wheel": WHEEL_VERTICES,
        "caliper": 4488,
        "primaries": FULL_EXPECTED[preset]["primaries"],
        "collectors": FULL_EXPECTED[preset]["collectors"],
        "clearance": FULL_EXPECTED[preset]["clearance"],
        "bend": FULL_EXPECTED[preset]["bend"],
    }
    expected.update(overrides)
    return expected


def validate_matrix(directory, min_fps):
    failures = []
    print(f"== matrix ({directory})")
    for preset in PRESETS:
        for camera in CAMERAS:
            stem = f"{preset}-{camera}"
            summary, errors = validate_case(
                directory, stem, preset_expected(preset, camera), min_fps)
            failures.extend(errors)
            if summary is not None:
                print_summary(summary)
    return failures


def validate_engine(directory, min_fps):
    failures = []
    print(f"== engine ({directory})")
    for preset in PRESETS:
        summary, errors = validate_case(
            directory, preset, preset_expected(preset, "engine"), min_fps)
        failures.extend(errors)
        if summary is not None:
            print_summary(summary)
    return failures


def validate_layouts(directory, min_fps):
    failures = []
    print(f"== layouts ({directory})")
    for layout in ("awd", "rwd", "fwd"):
        expected = preset_expected(
            "v8", "orbit", driveline_layout=layout,
            parts=LAYOUT_EXPECTED[layout]["parts"],
            static=LAYOUT_EXPECTED[layout]["static"])
        summary, errors = validate_case(
            directory, f"v8-{layout}-orbit", expected, min_fps)
        failures.extend(errors)
        if summary is not None:
            print_summary(summary)
    return failures


def validate_quality(directory, min_fps):
    failures = []
    print(f"== quality ({directory})")
    for quality, spec in QUALITY_EXPECTED.items():
        expected = preset_expected(
            "v8", "orbit", lod=spec["lod"],
            graphics_quality=spec["graphics_quality"],
            static=spec["static"], wheel=spec["wheel"], caliper=spec["caliper"])
        summary, errors = validate_case(
            directory, f"v8-orbit-{quality}", expected, min_fps)
        failures.extend(errors)
        if summary is not None:
            print_summary(summary)
    return failures


def validate_legacy(directory, min_fps):
    cases = ("chase", "front", "orbit", "engine", "turn", "inline6", "boxer6")
    cameras = {"chase": 0, "front": 1, "orbit": 2, "engine": 3,
               "turn": 2, "inline6": 3, "boxer6": 3}
    failures = []
    for case in cases:
        fields = {}
        log = directory / f"{case}.txt"
        image = directory / f"{case}.bmp"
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
            if (fields["error"] or fields["engine_preset"] != preset or
                    int(fields["camera"]) != cameras[case] or simulated <= 0):
                failures.append(f"{case}: invalid scenario, camera or simulation state")
            if (int(fields["window_width"]), int(fields["window_height"])) != (
                    WINDOW_WIDTH, WINDOW_HEIGHT):
                failures.append(f"{case}: capture resolution differs from 1434 x 869")
            if fps < min_fps:
                failures.append(f"{case}: {fps:.2f} FPS below {min_fps:.2f}")
            if not (0 <= center <= 1e-5 and 0 <= steer <= 0.001 and 0 <= camber <= 0.001):
                failures.append(f"{case}: wheel pose tolerance failed")
            if case == "turn" and abs(steering) < 0.1:
                failures.append("turn: insufficient steering to validate a nonzero pose")
            print(f"{case:8} {fps:5.2f} FPS, center {center:.3g} m, "
                  f"steer error {steer:.3g} deg, camber error {camber:.3g} deg, "
                  f"physics {fields['physics_factor']}x, "
                  f"underruns {fields['audio_underrun_blocks']}")
        except (KeyError, ValueError) as error:
            failures.append(f"{case}: {error}")
    return failures


def mode_for(directory):
    if (directory / "matrix").is_dir():
        return "phase6"
    if any((directory / f"{preset}-{camera}.txt").is_file()
           for preset in PRESETS for camera in CAMERAS):
        return "matrix"
    return "legacy"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--min-fps", type=float, default=55.0)
    args = parser.parse_args()
    if not math.isfinite(args.min_fps) or args.min_fps <= 0:
        parser.error("--min-fps must be positive and finite")

    mode = mode_for(args.directory)
    failures = []
    if mode == "legacy":
        failures = validate_legacy(args.directory, args.min_fps)
    elif mode == "phase6":
        failures += validate_matrix(args.directory / "matrix", args.min_fps)
        if (args.directory / "engine").is_dir():
            failures += validate_engine(args.directory / "engine", args.min_fps)
        failures += validate_layouts(args.directory / "layouts", args.min_fps)
        failures += validate_quality(args.directory / "quality", args.min_fps)
    else:
        failures += validate_matrix(args.directory, args.min_fps)

    for failure in failures:
        print(failure)
    if failures:
        print(f"{len(failures)} failure(s)")
    else:
        print("all checks passed")
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
