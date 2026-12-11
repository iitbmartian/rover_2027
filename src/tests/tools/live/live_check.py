#!/usr/bin/env python3
"""Check a running drive stack against live_stack.yaml, and drive it through the joystick.

usage: live_check.py <mock|bench|gazebo|unity|real> [--drive] [--kill] [--wheels-off-ground]

Start the stack first, with input:=joy, and source the workspace. --drive turns the wheels, --kill
also kills the brake node (it respawns released, and the wheels keep turning) and the teleop (it
stays dead, so restart the stack).
On the real rover --drive needs --wheels-off-ground, said by the person standing at it.
Exit status 0: no problem, 1: a problem or a failed step.
"""

import argparse
import sys
import threading
from pathlib import Path

from drive.drive_script import DriveScript
from drive.joy_pad import JoyPad
from expected_stack import ExpectedStack
from graph.stack_judge import StackJudge

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]


class LiveCheck:
    """One run against one target.

    Example:
        LiveCheck(ExpectedStack.load(path, "mock")).run(drive=True, kill=False)
    """

    def __init__(self, expected, window=5.0, settle=3.0):
        self._expected = expected
        self._window = window
        self._settle = settle  # s for discovery

    def run(self, drive, kill):
        # ROS is imported here, so the arguments and the judging work without it
        import rclpy
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

        rclpy.init()
        node = rclpy.create_node("live_check")
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def spin():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass

        thread = threading.Thread(target=spin, daemon=True)
        thread.start()
        try:
            passed = self._graph(node)
            if drive and passed:
                passed = self._drive(node, kill)
            return passed
        finally:
            executor.shutdown()
            thread.join(timeout=2.0)
            node.destroy_node()
            rclpy.try_shutdown()

    def _graph(self, node):
        import time

        from graph.stack_observer import StackObserver

        time.sleep(self._settle)
        observer = StackObserver(node, self._expected)
        observer.watch(self._window)
        judge = StackJudge(self._expected)
        problems = [
            *judge.nodes(observer.nodes()),
            *judge.wiring(observer.endpoints()),
            *judge.rates(observer.arrivals),
            *judge.frames(observer.edges),
        ]
        for name, times in observer.arrivals.items():
            if len(times) > 1:
                print(f"rate {name}: {judge.rate(times):.1f} Hz")
        if self._expected.tf_root is None:
            print("tf: not judged, the target has no tree")
        for problem in problems:
            print(f"FAIL {problem}")
        print(f"graph: {len(problems)} problems")
        return not problems

    def _drive(self, node, kill):
        from drive.drive_rig import DriveRig
        from rover_configs import ConfigFiles

        teleop = self._expected.teleop
        pad = JoyPad.load(REPO / teleop["device"], ConfigFiles().path(teleop["steering"]))
        script = DriveScript(DriveRig(node, self._expected), pad, self._expected)
        results = script.run(kill=kill)
        for result in results:
            print(f"{'pass' if result.passed else 'FAIL'} {result.name} {result.detail}")
        return all(r.passed for r in results)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("target")
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--kill", action="store_true")
    parser.add_argument("--wheels-off-ground", action="store_true")
    args = parser.parse_args(argv)
    expected = ExpectedStack.load(HERE / "live_stack.yaml", args.target)
    if args.kill and not args.drive:
        parser.error("--kill needs --drive")
    if args.drive and expected.hardware and not args.wheels_off_ground:
        parser.error("this target turns real wheels: add --wheels-off-ground")
    return 0 if LiveCheck(expected).run(args.drive, args.kill) else 1


if __name__ == "__main__":
    sys.exit(main())
