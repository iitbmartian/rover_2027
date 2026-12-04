#!/usr/bin/env python3
"""Compare the localisation filters in headless Gazebo.

ros2 run localisation_testing compare_in_sim.py                       # every world and setup
ros2 run localisation_testing compare_in_sim.py --world marsyard --setup wheels_imu_gps

Run it with no other simulator or rover node in this ROS domain. One run takes about 2 minutes.
"""

import argparse
import sys

from localisation_testing.scenarios import SETUPS, WORLDS, problems
from localisation_testing.sim_compare import run


def main():
    parser = argparse.ArgumentParser(description="compare the localisation filters in Gazebo")
    parser.add_argument("--world", nargs="*", choices=WORLDS, default=list(WORLDS))
    parser.add_argument("--setup", nargs="*", choices=list(SETUPS), default=list(SETUPS))
    parser.add_argument("--out", default="test-results/localisation", help="folder of the results")
    args = parser.parse_args()
    failed = []
    for world in args.world:
        for setup in args.setup:
            result = run(world, setup, args.out)
            failed += [f"{world} / {setup}: {p}" for p in problems(world, setup, result)]
    print("\n".join(failed) if failed else "no problems")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
