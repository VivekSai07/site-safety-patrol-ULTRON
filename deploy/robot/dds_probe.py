#!/usr/bin/env python3
"""Do camera frames arrive with this shell's DDS setting? Used by relay-entry.sh. Subscribes only.

Prints the colour and depth frame rates and exits 0 when colour, depth and the colour camera_info
all arrive (at any rate: a slow camera is still a camera; scripts/b2_check.py judges the rates).
With --table it prints b2_check's sensor table as well.
"""
import argparse
import importlib.util
import sys
from pathlib import Path

APP = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(APP / "src"))
spec = importlib.util.spec_from_file_location("b2_check", APP / "scripts" / "b2_check.py")
b2_check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(b2_check)

from ultron.preflight import CAMERA_ONLY, GROUPS, evaluate, table  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=3.0, help="how long to count frames")
    parser.add_argument("--discovery", type=float, default=4.0, help="how long to wait for the drivers to be found first")
    parser.add_argument("--table", action="store_true")
    args = parser.parse_args()
    rates, missing_types, _ = b2_check.measure(args.seconds, args.discovery)
    camera = [rates.get(topic, 0.0) for topic in GROUPS["camera"]["topics"]]
    if args.table:
        print(table(evaluate(rates, CAMERA_ONLY, missing_types)[1]))
    # the relay sends a colour frame only with a depth image: the slower of the two is what gets through
    print(f"FRAMES {min(camera[0], camera[1]):.1f}")
    return 0 if min(camera) > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
