"""rover calibrate: measure a sensor value of a wheel and write it after a yes."""

from ..base import Command


class CalibrateCommand(Command):
    name = "calibrate"
    group = "Robot"
    usage = (
        "calibrate wheel <wheel> steer|drive "
        "zero|current|sign|turns|offset|backlash|harmonics [--turns N] [--duty D] [--dry-run]"
    )
    description = "measure a wheel's sensor calibration, written only after a yes"

    def arguments(self, parser):
        parser.add_argument("part", choices=["wheel"])
        parser.add_argument("wheel", choices=["fr", "fl", "br", "bl"])
        parser.add_argument("motor", choices=["steer", "drive"])
        parser.add_argument(
            "step",
            choices=["zero", "current", "sign", "turns", "offset", "backlash", "harmonics"],
        )
        parser.add_argument("--turns", help="step turns: output turns made")
        parser.add_argument("--duty", help="step harmonics: in place of the duty in harmonics.yaml")
        parser.add_argument("--dry-run", action="store_true", help="show the value, write nothing")

    def run(self, args) -> int:
        words = ["ros2", "run", "rover_drive_control", "calibrate_wheel"]
        words += [args.wheel, args.motor, args.step]
        words += ["--file", str(self._context.repo / "configs/mobility/calibration.yaml")]
        if args.step == "harmonics":
            words += ["--settings", str(self._context.repo / "configs/mobility/harmonics.yaml")]
        if args.turns:
            words += ["--turns", args.turns]
        if args.duty:
            words += ["--duty", args.duty]
        if args.dry_run:
            words.append("--dry-run")
        return self._context.ros.run(words, check=False)
