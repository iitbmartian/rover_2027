"""The calibration values of one wheel, each fitted from the samples of its motors."""

from dataclasses import dataclass, field
from datetime import datetime

from rover_joints.calibration.fits.calibration_fit import CalibrationFit, FitError
from rover_joints.calibration.fits.harmonic_fit import HarmonicFit
from rover_joints.calibration.fits.harmonic_report import HarmonicReport
from rover_joints.calibration.fits.sweep_fit import SweepFit

STEPS = ("zero", "signs", "sweep", "turns")


@dataclass(frozen=True)
class FitResult:
    """What a step found: the values by motor, as the keys of sensors.yaml, a line for the person
    and the path of a report when there is one."""

    message: str
    steer: dict = field(default_factory=dict)
    drive: dict = field(default_factory=dict)
    report: str = ""
    numbers: dict = field(default_factory=dict)  # what the window shows beside the values

    def of(self, motor):
        return self.steer if motor == "steer" else self.drive


class WheelFits:
    """config: the WheelConfig of the wheel, samples: its BoardSamples, folder: where the report
    of a sweep goes.

    Example:
        fits = WheelFits(config, samples, folder)
        fits.ran("steer", run_samples, duty=0.1)   # after each short run of the signs step
        found = fits.fit("signs")                  # found.steer["magnet_sign"]
    """

    def __init__(self, config, samples, folder):
        self._config, self._samples, self._folder = config, samples, folder
        self._last_run = {}  # motor -> (samples, duty)
        self._found = {}  # (motor, key) -> a sign the signs step found: it counts before it is saved
        self._rest = []  # the samples of the zero, for when a sign is found after it
        self._steps = {
            "zero": self._zero,
            "signs": self._signs,
            "sweep": self._sweep,
            "turns": self._turns,
        }

    def ran(self, motor, samples, duty):
        """Note a run that ended: its samples and the duty, positive as a positive joint effort."""
        self._last_run[motor] = (samples, duty)

    def fit(self, step, motor="steer", turns=0.0):
        """The FitResult of a step. FitError says what is missing."""
        if step not in self._steps:
            raise FitError(f"step {step!r} is not one of {', '.join(STEPS)}")
        return self._steps[step](motor, turns)

    # -- at rest ----------------------------------------------------------------------
    def _number(self, motor):
        return self._config.numbers[motor]

    def _sign(self, motor, key):
        """The sign the signs step found, else the one of the files."""
        return self._found.get((motor, key), getattr(getattr(self._config.calibration, motor), key))

    def _zero(self, *_):
        self._rest = self._samples.recent(self._number("steer"))
        zero = CalibrationFit(self._rest).zero(self._sign("steer", "magnet_sign"))
        return FitResult("zero from the magnet at rest", {"magnet_zero": zero})

    # -- of a short run ---------------------------------------------------------------
    def _signs(self, *_):
        found = {}
        for motor in ("steer", "drive"):
            if motor not in self._last_run:
                raise FitError(f"run the {motor} motor first")
            samples, duty = self._last_run[motor]
            fit = CalibrationFit(samples)
            # read_sign is applied after the calibration: the fitted signs leave it out
            read = int(self._config.read_sign[motor])
            if motor == "drive":
                found[motor] = {"quad_sign": read * fit.quad_sign(duty)}
            else:
                magnet, quad = fit.signs(duty)
                found[motor] = {"magnet_sign": read * magnet, "quad_sign": read * quad}
        self._found = {(m, k): v for m, values in found.items() for k, v in values.items()}
        message = "signs from a short run of each motor"
        if self._rest:  # the zero is a count of the magnet's direction
            zero = CalibrationFit(self._rest).zero(found["steer"]["magnet_sign"])
            found["steer"]["magnet_zero"] = zero
            message += "; the zero is taken again for the new magnet sign"
        return FitResult(message, found["steer"], found["drive"])

    def _turns(self, motor, turns):
        samples = self._samples.marked(self._number(motor))
        counts = CalibrationFit(samples).counts_per_turn(turns)
        # read_scale multiplies the reading afterwards
        value = {"counts_per_turn": round(counts * self._config.read_scale[motor], 1)}
        return FitResult(f"counts of {turns:g} turns of the {motor}", **{motor: value})

    # -- of the sweep, which the steering only has --------------------------------------
    def _sweep(self, *_):
        """Harmonics, play, coupling and the rate sensor from the sweep marked on both motors."""
        magnet_sign, quad_sign = (
            self._sign("steer", "magnet_sign"),
            self._sign("steer", "quad_sign"),
        )
        counts = self._config.steer_counts
        samples = self._samples.marked(self._number("steer"))
        drive = self._samples.marked(self._number("drive"))
        result = HarmonicFit(samples, counts).result()
        sweep = SweepFit(samples, drive, quad_sign, counts)
        gyro_sign, gyro_scale = sweep.gyro(magnet_sign)
        play = CalibrationFit(samples).backlash(magnet_sign, quad_sign, counts)
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{self._config.wheel}_sweep.csv"
        report = HarmonicReport(self._folder / name).write(result)
        values = {
            f"harmonic_{key}": round(getattr(result.correction, key), 2)
            for key in ("a1", "b1", "a2", "b2")
        }
        coupling = round(sweep.coupling(self._sign("drive", "quad_sign")), 1)
        return FitResult(
            "sweep fitted",
            {
                **values,
                "backlash": round(play, 2),
                "gyro_sign": gyro_sign,
                "gyro_scale": round(gyro_scale, 4),
            },
            {"coupling": coupling},
            str(report),
            {"rms": result.rms, "worst": result.worst, "held_out": result.held_out},
        )
