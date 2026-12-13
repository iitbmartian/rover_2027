"""One case as a program of its own, so that a run that hangs or dies takes nothing else with it.

SIGINT or SIGTERM cancel it: everything it started is stopped before it ends.
"""

import argparse
import signal
import sys
import traceback

from rover_localization_base.base_settings import WHEEL_INPUTS

from localisation_testing.filters import ALGORITHMS
from localisation_testing.simulators import SIMULATORS

CANCELLED = 130  # exit code


def cancel_on_signals():
    """The first signal raises KeyboardInterrupt, later ones are ignored while cleaning up."""

    def handler(signum, frame):
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        raise KeyboardInterrupt

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description="one case of the localisation comparison")
    parser.add_argument("--kind", required=True, choices=["sim", "quick"])
    parser.add_argument("--world", required=True)
    parser.add_argument("--setup", required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--algorithm", nargs="+", choices=list(ALGORITHMS), required=True)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--simulator", default="gazebo", choices=sorted(SIMULATORS))
    parser.add_argument(
        "--wheel-input", nargs="+", default=["individual_wheels"], choices=WHEEL_INPUTS
    )
    parser.add_argument("--base-config", default="", help="base settings file of the run")
    a = parser.parse_args(argv)
    cancel_on_signals()
    # imported here: the rest of the package, and its tests, do not need ROS for this module
    from localisation_testing import compare, sim_compare
    from localisation_testing.scenarios import table

    try:
        if a.kind == "quick":
            result = compare.run(
                a.setup, a.out, a.algorithm, a.name, a.base_config, tuple(a.wheel_input)
            )
        else:
            result = sim_compare.run(
                a.world,
                a.setup,
                a.out,
                a.algorithm,
                a.gui,
                a.name,
                a.base_config,
                a.simulator,
                tuple(a.wheel_input),
            )
    except KeyboardInterrupt:
        print("cancelled", flush=True)
        return CANCELLED
    except Exception:
        traceback.print_exc()
        return 1
    print(table(a.world, a.setup, result), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
