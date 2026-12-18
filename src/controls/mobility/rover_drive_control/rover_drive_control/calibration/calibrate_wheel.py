"""calibrate_wheel: `rover calibrate wheel`, the client of the run and calibration services."""

import argparse
import sys
import time
from datetime import date

import rclpy
import yaml
from rover_msgs.srv import CalibrateWheel, RunMotor
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.calibration.calibration_file import CalibrationFile
from rover_drive_control.calibration.calibration_session import CalibrationSession, Request

STEPS = ("zero", "current", "sign", "turns", "offset", "backlash")
MOTORS = {"steer": 1, "drive": 2}  # wheel.steer_motor and wheel.drive_motor of the target's file
RUN_SECONDS = 2.0
TIMEOUT = 10.0  # s for a service to answer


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

    def run(self, wheel, motor, duty=0.0):
        request = RunMotor.Request(
            wheel=wheel,
            motor=MOTORS[motor],
            duty=float(duty),
            duration=RUN_SECONDS,
            confirm=True,
        )
        answer = self._call(self._run, request)
        if answer.success:
            time.sleep(RUN_SECONDS + 0.5)
        return answer.success, answer.message


def parse(argv):
    parser = argparse.ArgumentParser(prog="rover calibrate wheel", description=__doc__)
    parser.add_argument("wheel", choices=WHEELS)
    parser.add_argument("motor", choices=list(MOTORS))
    parser.add_argument("step", choices=STEPS)
    parser.add_argument("--turns", type=float, default=0.0, help="step turns: output turns made")
    parser.add_argument("--dry-run", action="store_true", help="fit and show, write nothing")
    parser.add_argument("--file", required=True, help="the calibration file to write")
    args = parser.parse_args(argv)
    if args.step == "turns" and not args.turns > 0:
        parser.error("step turns needs --turns above 0")
    return args


def main(argv=None):
    args = parse(sys.argv[1:] if argv is None else argv)
    rclpy.init()
    node = rclpy.create_node("calibrate_wheel")
    session = CalibrationSession(
        RoverServices(node), CalibrationFile(args.file), input, print, date.today().isoformat()
    )
    try:
        request = Request(args.wheel, args.motor, args.step, args.turns, args.dry_run)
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
