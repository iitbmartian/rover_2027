"""Stand-ins for the tests of the sensor window: a wheel that remembers its calls, and what
its steps find."""

from types import SimpleNamespace

from rover_configs import ConfigFiles
from rover_joints.calibration.fits.wheel_fits import FitResult
from rover_joints.calibration.session.calibration_file import CalibrationFile
from rover_joints.calibration.session.run_settings import RunSettings

FILES = ConfigFiles(share=None)
SENSORS = FILES.path("joints/mobility/calibration/sensors.yaml")
OLD_ZERO = CalibrationFile(SENSORS).values("fl", "steer")["magnet_zero"]  # of the file now
RUNS = RunSettings.read(FILES.path("joints/mobility/calibration/runs.yaml"))


def unverified_sensors(folder):
    """A copy of sensors.yaml in this folder in which nobody verified a wheel yet."""
    path = folder / "sensors.yaml"
    text = SENSORS.read_text(encoding="utf-8")
    path.write_text(text.replace("status: verified", "status: unverified"), encoding="utf-8")
    return path


class Wheel:
    """A RoverWheel that remembers the calls and fits what the test says."""

    def __init__(self, refuse="", fits=None):
        self.config = SimpleNamespace(wheel="fl")
        self.calls, self.seconds, self._refuse = [], [], refuse
        self._fits = fits or {}

        self.waiting, self.begun = "", 0

    def begin(self):
        self.begun += 1

    def mark(self, *motors):
        self.calls.append(("mark", motors))

    def run(self, motor, duty, seconds, until_end=False):
        self.calls.append(("run", motor, duty, until_end))
        self.seconds.append(seconds)
        return (False, self._refuse) if self._refuse else (True, "the time is over")

    def stop(self):
        self.calls.append(("stop",))

    def fit(self, step):
        self.calls.append(("fit", step))
        found = self._fits[step]
        if isinstance(found, Exception):
            raise found
        return found


FOUND = {
    "zero": FitResult("zero", {"magnet_zero": 500}),
    "signs": FitResult("signs", {"magnet_sign": -1, "quad_sign": 1}, {"quad_sign": -1}),
    "sweep": FitResult(
        "sweep",
        {"harmonic_a1": 12.5, "backlash": 0.4, "gyro_sign": 1, "gyro_scale": 1.2},
        {"coupling": 5200.5},
    ),
}


class FilterWheel(Wheel):
    """A wheel for the filter window: it records what a rest and a run would."""

    def __init__(self, config, rest, moving, refuse=""):
        super().__init__(refuse=refuse)
        self.config = config
        self._rest, self._moving = rest, moving

    def watch(self, seconds):
        self.calls.append(("watch", seconds))
        return self._rest

    def recording(self, motor="steer"):
        return self._moving
