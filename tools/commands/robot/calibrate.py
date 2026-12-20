"""rover calibrate: the windows that measure the wheel sensors and tune the steering filter."""

from ..base import Command

PROGRAMS = {"sensors": "calibrate_sensors", "filter": "calibrate_filter"}


class CalibrateCommand(Command):
    """Opens a window of rover_joints on this computer, which talks to the rover over ROS. The
    sensor window measures the zero, the signs, the steering sweep and the drive counts per turn of
    one wheel; the filter window, run after it, fits the noise of the steering filter from a rest
    and a moving recording. Motors turn only through the Bench, in runs of 2 s that are renewed;
    closing the window stops them. The values go to configs/joints/mobility/calibration/ and to the
    running wheel_joints. The wheels must be off the ground. Needs a screen.

    Example: rover calibrate sensors; rover calibrate filter --wheel fr
    """

    name = "calibrate"
    group = "Robot"
    usage = "calibrate sensors|filter [--wheel fl|fr|bl|br]"
    description = "measure the sensors of a wheel, or tune its steering filter, in a window"
    see_also = ("bench", "params")
    summaries = {usage: "wheel sensors, then the steering filter"}

    def arguments(self, parser):
        parser.add_argument("window", choices=tuple(PROGRAMS), help="sensors, then filter")
        parser.add_argument("--wheel", choices=("fl", "fr", "bl", "br"), default="fl")

    def run(self, args) -> int:
        context = self._context
        if not context.ros.built and not context.shell.dry_run:
            raise SystemExit("build first: rover build")
        configs = context.repo / "configs"
        command = ["ros2", "run", "rover_joints", PROGRAMS[args.window]]
        return context.ros.run([*command, "--configs", str(configs), "--wheel", args.wheel])
