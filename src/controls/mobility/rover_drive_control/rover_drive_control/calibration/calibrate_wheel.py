"""calibrate_wheel: `rover calibrate wheel`, the client of the run and calibration services."""

import argparse
import sys
import time
from datetime import date
from pathlib import Path

import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from rover_configs import ConfigFiles
from rover_msgs.srv import CalibrateWheel, RunMotor
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.calibration.calibration_file import CalibrationFile
from rover_drive_control.calibration.calibration_session import CalibrationSession, Request
from rover_drive_control.calibration.harmonic_settings import HarmonicSettings

STEPS = ("zero", "current", "sign", "turns", "offset", "backlash", "harmonics")
MOTORS = {"steer": 1, "drive": 2}  # wheel.steer_motor and wheel.drive_motor of the target's file
RUN_SECONDS = 2.0
TIMEOUT = 40.0  # s for a service to answer; a busy Pi takes its time
VALID = 20.0  # s after which wheel_boards refuses to start a run; well below TIMEOUT
MARGIN = 5.0  # s a run may end late


class RoverServices:
    """The two services of wheel_boards, called and waited for."""

    def __init__(self, node):
        self._node = node
        self._run = node.create_client(RunMotor, "mobility/run_motor")
        self._calibrate = node.create_client(CalibrateWheel, "mobility/calibrate")

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=TIMEOUT):
            raise RuntimeError(f"{client.srv_name} is not served: start wheel_boards")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=TIMEOUT)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} did not answer in {TIMEOUT} s")
        return future.result()

    def calibrate(self, wheel, motor, step, turns=0.0):
        request = CalibrateWheel.Request(
            wheel=wheel, motor=MOTORS[motor], step=step, turns=float(turns)
        )
        answer = self._call(self._calibrate, request)
        return answer.success, answer.message, yaml.safe_load(answer.values) or {}

    def run(self, wheel, motor, duty=0.0, seconds=RUN_SECONDS, until_end=False):
        """Run the motor and wait for the end of the run. Giving up, or Ctrl-C, stops it."""
        expires = self._node.get_clock().now() + Duration(seconds=VALID)
        request = RunMotor.Request(
            wheel=wheel,
            motor=MOTORS[motor],
            duty=float(duty),
            duration=float(seconds),
            confirm=True,
            expires=expires.to_msg(),
            until_end=until_end,
        )
        try:
            answer = self._call(self._run, request)
            if answer.success:
                self._wait(answer.record, seconds)
        except (RuntimeError, KeyboardInterrupt):
            print("stopping the motor, keep clear of it")
            self._call(self._run, RunMotor.Request(stop=True))
            raise
        return answer.success, answer.message

    @staticmethod
    def _wait(record, seconds):
        """Until the record of the run is written; its time when that is on another computer."""
        summary = Path(record).with_suffix(".yaml")
        latest = time.monotonic() + seconds + MARGIN
        while time.monotonic() < latest and not summary.exists():
            time.sleep(0.05)


def parse(argv):
    parser = argparse.ArgumentParser(prog="rover calibrate wheel", description=__doc__)
    parser.add_argument("wheel", choices=WHEELS)
    parser.add_argument("motor", choices=list(MOTORS))
    parser.add_argument("step", choices=STEPS)
    parser.add_argument("--turns", type=float, default=0.0, help="step turns: output turns made")
    parser.add_argument("--duty", type=float, help="step harmonics: in place of the file's duty")
    parser.add_argument("--settings", help="step harmonics: in place of mobility/harmonics.yaml")
    parser.add_argument("--dry-run", action="store_true", help="fit and show, write nothing")
    parser.add_argument("--file", required=True, help="the calibration file to write")
    args = parser.parse_args(argv)
    if args.step == "turns" and not args.turns > 0:
        parser.error("step turns needs --turns above 0")
    args.harmonics = None
    if args.step == "harmonics":
        try:
            path = args.settings or ConfigFiles().path("mobility/harmonics.yaml")
            args.harmonics = HarmonicSettings.read(path, args.wheel, args.duty)
        except (OSError, ValueError) as error:
            parser.error(str(error))
    return args


def main(argv=None):
    args = parse(sys.argv[1:] if argv is None else argv)
    # Ctrl-C must leave ROS usable, to stop a motor that runs
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("calibrate_wheel")
    session = CalibrationSession(
        RoverServices(node), CalibrationFile(args.file), input, print, date.today().isoformat()
    )
    try:
        request = Request(
            args.wheel, args.motor, args.step, args.turns, args.dry_run, args.harmonics
        )
        code = session.do(request)
    except (RuntimeError, KeyError, OSError) as error:
        print(f"not calibrated: {error}")
        code = 1
    except (KeyboardInterrupt, EOFError):
        print("\nnothing written")
        code = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)
