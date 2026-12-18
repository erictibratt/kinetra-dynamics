#!/usr/bin/env python3
"""Write a deterministic drive-then-idle replay for the idle-tone regression.

Inputs: throttle 0.7 for 4 s, brake 0.8 from 4 to 5.5 s, then zero demand while
the DCT returns to idle in 1st gear.  Use with:

  ./build/release/kinetra_cli.exe --config configs/v8.json --drive --gearbox dct \
    --play-replay captures/idle-after-drive.replay --threads 10 --layer exhaust \
    --wav captures/idle-after-drive.wav
"""

import argparse
import pathlib


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=pathlib.Path)
    parser.add_argument("--seconds", type=float, default=32.0)
    parser.add_argument("--dt", type=float, default=0.005)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rows = [
        "kinetra_replay_v1",
        "time_s,dt_s,throttle,brake,steer,handbrake,clutch,shift_up,shift_down,reset,ignition,reverse",
    ]
    t = 0.0
    while t < args.seconds - 1e-9:
        throttle = 0.7 if t < 4.0 else 0.0
        brake = 0.8 if 4.0 <= t < 5.5 else 0.0
        rows.append(f"{t:.15g},{args.dt},{throttle},{brake},0,0,0,0,0,0,1,0")
        t += args.dt
    args.output.write_text("\n".join(rows) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
