"""The node calibrate_wheel: measures one sensor value of a wheel and writes it after a yes."""

import argparse
import sys
import threading
from contextlib import contextmanager
from datetime import date
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rover_configs import ConfigFiles
from rover_node_kit.values.wheels import WHEELS

from rover_drive_calibration.runs.harmonic_settings import HarmonicSettings
from rover_drive_calibration.runs.run_settings import RunSettings
from rover_drive_calibration.session.calibration_file import CalibrationFile
from rover_drive_calibration.session.calibration_session import CalibrationSession, Request
from rover_drive_calibration.session.rover_wheel import RoverWheel
from rover_drive_calibration.session.wheel_config import (
    MOTORS,
    RUNS_FILE,
    WHEELS_FILE,
    WheelConfig,
)

STEPS = ("zero", "current", "sign", "turns", "offset", "backlash", "harmonics")


class CalibrateWheel:
    """One call of `rover calibrate wheel`.

    Example:
        args = CalibrateWheel.parse(["fr", "steer", "zero", "--configs", "configs"])
        code = CalibrateWheel(args).run()
    """

    def __init__(self, args):
        self._args = args

    @staticmethod
    def parse(argv):
        """The arguments; args.files holds the ConfigFiles, args.request the Request."""
        parser = argparse.ArgumentParser(prog="rover calibrate wheel", description=__doc__)
        add = parser.add_argument
        add("wheel", choices=WHEELS)
        add("motor", choices=MOTORS)
        add("step", choices=STEPS)
        add("--turns", type=float, default=0.0, help="step turns: output turns made")
        add("--duty", type=float, help="step harmonics: in place of the file's duty")
        add("--dry-run", action="store_true", help="fit and show, write nothing")
        add("--configs", required=True, help="the folder configs/ to read and to write")
        args = parser.parse_args(argv)
        if args.step == "turns" and not args.turns > 0:
            parser.error("step turns needs --turns above 0")
        args.files = ConfigFiles(share=None, checkout=Path(args.configs))
        try:
            args.request = CalibrateWheel._request(args)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        return args

    @staticmethod
    def _request(args):
        path, harmonics = args.files.path(RUNS_FILE), None
        if args.step == "harmonics":
            harmonics = HarmonicSettings.read(path, args.wheel, args.duty)
        return Request(
            args.wheel,
            args.motor,
            args.step,
            RunSettings.read(path),
            turns=args.turns,
            dry_run=args.dry_run,
            harmonics=harmonics,
        )

    def run(self):
        """Do the step. Returns the exit code."""
        try:
            with self._node() as node:
                return self._session(node).do(self._args.request)
        except (RuntimeError, KeyError, ValueError, OSError) as error:
            print(f"not calibrated: {error}")
        except (KeyboardInterrupt, EOFError):
            print("\nnothing written")
        return 1

    def _session(self, node):
        files, request = self._args.files, self._args.request
        config = WheelConfig.read(files, request.wheel)
        return CalibrationSession(
            RoverWheel(node, config, request.runs),
            CalibrationFile(files.path(WHEELS_FILE)),
            input,
            print,
            date.today().isoformat(),
        )

    @staticmethod
    @contextmanager
    def _node():
        """The node, spinning on its own thread: samples arrive while a question waits."""
        # Ctrl-C must leave ROS usable, to stop a motor that turns
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("calibrate_wheel")
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        def spin():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass  # the calibration is over

        thread = threading.Thread(target=spin, daemon=True)
        thread.start()
        try:
            yield node
        finally:
            executor.shutdown()
            thread.join(timeout=2.0)
            node.destroy_node()
            rclpy.shutdown()


def main():
    """ros2 run rover_drive_calibration calibrate_wheel."""
    sys.exit(CalibrateWheel(CalibrateWheel.parse(sys.argv[1:])).run())
