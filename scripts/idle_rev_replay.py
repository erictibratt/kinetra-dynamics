#!/usr/bin/env python3
"""Write a deterministic manual-clutch free-rev replay for idle regression.

The car is stationary in 1st gear with the clutch pedal pressed (disengaged)
from 4 s.  A 0.55 s throttle pulse (0.10) revs the engine to roughly 4000 RPM;
releasing the throttle must let it return to the idle governor target instead
of sticking at a high RPM.  Use with:

  ./build/release/kinetra_cli.exe --engine boxer6 --drive --manual \
    --play-replay captures/idle-rev-boxer6.replay --preset configs/r8-oval.json \
    --threads 4 --trace captures/idle-rev-boxer6.csv
"""

import argparse
import pathlib


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=pathlib.Path)
    parser.add_argument("--seconds", type=float, default=14.0)
    parser.add_argument("--dt", type=float, default=0.005)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rows = [
        "kinetra_replay_v1",
        "time_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition,reverse",
    ]
    t = 0.0
    while t < args.seconds - 1e-9:
        throttle = 0.10 if 4.0 <= t < 4.55 else 0.0
        clutch = 0.0 if t >= 4.0 else 1.0
        rows.append(f"{t:.15g},{args.dt},{throttle},0,0,0,{clutch},0,0,0,1,0")
        t += args.dt
    args.output.write_text("\n".join(rows) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
