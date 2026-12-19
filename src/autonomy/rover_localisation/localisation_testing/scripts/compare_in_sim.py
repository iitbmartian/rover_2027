#!/usr/bin/env python3
"""Compare the localisation filters in Gazebo without the window, and write the report.

ros2 run localisation_testing compare_in_sim.py                       # every world and setup
ros2 run localisation_testing compare_in_sim.py --world marsyard --setup wheels_imu_gps

One run takes about 2 minutes.
"""

import argparse
import sys

from localisation_testing import noise
from localisation_testing.filters import ALGORITHMS
from localisation_testing.plan import QUICK, Selection, make_plan
from localisation_testing.scenarios import SETUPS, UNITY_WORLDS, WORLDS, problems
from localisation_testing.session import DOMAIN, Session
from localisation_testing.simulators import SIMULATORS


def main():
    parser = argparse.ArgumentParser(
        description="compare the localisation filters in Gazebo or Unity"
    )
    parser.add_argument(
        "--algorithm", nargs="+", choices=list(ALGORITHMS), default=list(ALGORITHMS)
    )
    parser.add_argument(
        "--simulator",
        choices=sorted(SIMULATORS),
        default="gazebo",
        help="gazebo, or unity (see README)",
    )
    parser.add_argument(
        "--world", nargs="*", choices=[*WORLDS, *UNITY_WORLDS], default=None,
        help="default: empty_world and marsyard in Gazebo, mars_1 in Unity",
    )  # fmt: skip
    parser.add_argument("--setup", nargs="*", choices=list(SETUPS), default=list(SETUPS))
    parser.add_argument("--quick", nargs="*", choices=QUICK, default=[])
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--gui", action="store_true", help="Gazebo with its window")
    parser.add_argument("--domain", type=int, default=DOMAIN, help="ROS_DOMAIN_ID of the runs")
    parser.add_argument("--out", default="test-results/localisation", help="folder of the results")
    parser.add_argument(
        "--set",
        nargs="+",
        default=[],
        metavar="NAME=VALUE",
        help=f"sensor noise for these runs: {', '.join(noise.FIELDS)}",
    )
    a = parser.parse_args()
    try:
        changes = tuple(noise.parse(a.set).items())
    except ValueError as problem:
        parser.error(str(problem))
    worlds = a.world or (["mars_1"] if a.simulator == "unity" else ["empty_world", "marsyard"])
    selection = Selection(
        tuple(a.algorithm),
        tuple(worlds),
        tuple(a.setup),
        tuple(a.quick),
        a.repeats,
        a.gui,
        changes,
        a.simulator,
    )
    session = Session(make_plan(selection), selection, a.out, domain=a.domain)

    def tell(kind, value):
        if kind == "case":
            print(f"--- run {value[0]} of {value[1]}: {value[2].name}", flush=True)
        elif kind == "line" and not value.startswith("STAGE"):
            print(value, flush=True)

    try:
        paths = session.run(tell)
    except KeyboardInterrupt:
        session.cancel()
        return 130
    failed = []
    for result in session.results:
        if "error" in result:
            failed.append(f"{result['world']} / {result['setup']}: the run failed")
        elif result["kind"] == "sim":
            found = problems(result["world"], result["setup"], result)
            failed += [f"{result['world']} / {result['setup']}: {p}" for p in found]
    print("\n".join(failed) if failed else "no problems")
    print(f"report: {paths['report.pdf']}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
