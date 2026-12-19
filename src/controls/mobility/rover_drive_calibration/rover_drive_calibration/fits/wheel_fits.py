"""The calibration values of one wheel, each fitted from the samples of its motor."""

from datetime import datetime

from rover_drive_control.calibration.calibration_parameters import HARMONICS

from rover_drive_calibration.fits.calibration_fit import CalibrationFit, FitError
from rover_drive_calibration.fits.harmonic_fit import HarmonicFit
from rover_drive_calibration.fits.harmonic_report import HarmonicReport

FITTED = "fitted, not written"


class WheelFits:
    """config: the WheelConfig of the wheel, samples: its BoardSamples, folder: where the report of
    a harmonics fit goes.

    Example:
        fits = WheelFits(config, samples, folder)
        message, values = fits.fit("zero", "steer")  # values: {calibration key: value}
    """

    def __init__(self, config, samples, folder):
        self._config, self._samples, self._folder = config, samples, folder
        self._last_run = {}  # motor -> (samples, duty)
        self._steps = {
            "zero": self._zero,
            "current": self._current,
            "sign": self._sign,
            "turns": self._turns,
            "offset": self._offset,
            "backlash": self._backlash,
            "harmonics": self._harmonics,
        }

    def ran(self, motor, samples, duty):
        """Note a run that ended: its samples and the duty, positive as a positive joint effort."""
        self._last_run[motor] = (samples, duty)

    def fit(self, step, motor, turns=0.0):
        """(what to tell the person, {calibration key: value}). FitError says what is missing."""
        if step not in self._steps:
            raise FitError(f"step {step!r} is not one of {', '.join(self._steps)}")
        return self._steps[step](motor, turns)

    # -- at rest -------------------------------------------------------------------
    def _recent(self, motor):
        return CalibrationFit(self._samples.recent(self._config.numbers[motor]))

    def _zero(self, motor, _):
        if motor != "steer":
            raise FitError("the drive has no zero")
        sign = self._config.calibration.steer.magnet_sign
        return FITTED, {"magnet_zero": self._recent(motor).zero(sign)}

    def _current(self, motor, _):
        return FITTED, {"current_offset": self._recent(motor).current_offset()}

    # -- of a motion ---------------------------------------------------------------
    def _marked(self, motor):
        return self._samples.marked(self._config.numbers[motor])

    def _moved(self, motor):
        """The samples since the mark, else those of the last run."""
        return self._marked(motor) or self._last_run.get(motor, ([], 0.0))[0]

    def _sign(self, motor, _):
        if motor not in self._last_run:
            raise FitError("run this motor first")
        samples, duty = self._last_run[motor]
        fit = CalibrationFit(samples)
        # read_sign is applied after the calibration: the fitted signs leave it out
        read_sign = int(self._config.read_sign[motor])
        if motor == "drive":
            return FITTED, {"quad_sign": read_sign * fit.quad_sign(duty)}
        magnet, quad = fit.signs(duty)
        return FITTED, {"magnet_sign": read_sign * magnet, "quad_sign": read_sign * quad}

    def _turns(self, motor, turns):
        counts = CalibrationFit(self._moved(motor)).counts_per_turn(turns)
        # read_scale multiplies the reading afterwards
        return FITTED, {"quad_counts_per_turn": counts * self._config.read_scale[motor]}

    # -- of the magnet against the quadrature, which only the steering has -----------
    def _both_sensors(self, motor):
        """What the fits of both sensors need: their signs and the counts per turn."""
        if motor != "steer":
            raise FitError("the drive has no magnet to compare with its encoder")
        steer = self._config.calibration.steer
        return steer.magnet_sign, steer.quad_sign, self._config.steer_counts

    def _offset(self, motor, _):
        both = self._both_sensors(motor)
        turns = CalibrationFit(self._moved(motor)).relative_offset(*both)
        return FITTED, {"magnet_to_quad_offset": 360.0 * turns}

    def _backlash(self, motor, _):
        both = self._both_sensors(motor)
        return FITTED, {"backlash": round(CalibrationFit(self._marked(motor)).backlash(*both), 2)}

    def _harmonics(self, motor, _):
        """The message is the path of the report."""
        _, _, counts = self._both_sensors(motor)
        result = HarmonicFit(self._marked(motor), counts).result()
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{self._config.wheel}_harmonics.csv"
        report = HarmonicReport(self._folder / name).write(result)
        values = {key: round(getattr(result.correction, f), 2) for key, f in HARMONICS.items()}
        return str(report), values
