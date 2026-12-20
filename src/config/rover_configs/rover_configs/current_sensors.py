"""The current sensor of each motor, from configs/can/current_sensors.yaml.

A board sends the raw ADC reading of its current sensors. The file names the sensor of each motor by
its profile and gives the op-amp and the ADC behind it, which together make a zero and a scale:
amps = (reading - zero) * scale. The board node applies them, so they are no part of a board's
config hash.
"""

from dataclasses import dataclass

from rover_configs.config_error import ConfigError

FILE = "can/current_sensors.yaml"
MOTORS = ("motor1", "motor2")
DIGITS = 9  # kept of a zero and a scale


@dataclass(frozen=True)
class CurrentSensor:
    """One motor's sensor as its board node needs it.

    Example:
        >>> CurrentSensor("20A", zero=128.0, scale=0.25).amps(132)
        1.0
    """

    profile: str
    zero: float  # reading at 0 A
    scale: float  # A per step of the reading, below 0 when the op-amp inverts

    def amps(self, reading):
        """The current of a raw reading."""
        return (reading - self.zero) * self.scale


class CurrentSensorFile:
    """Reads the sensors from the Section of the file.

    Args:
        file: the Section of can/current_sensors.yaml.
        boards: the names of the boards that send a current.

    Example:
        >>> CurrentSensorFile(file, ["fr"]).sensors()[("fr", "motor1")].profile  # doctest: +SKIP
        '20A'
    """

    def __init__(self, file, boards):
        self._file = file
        self._boards = tuple(boards)
        self._volts_per_step = self._above_zero("adc.volts") / self._above_zero("adc.steps")
        self._gain = file.value("amplifier.gain", float)
        if self._gain == 0.0:
            raise ConfigError(f"{FILE}: amplifier.gain must not be 0")
        self._offset = file.value("amplifier.offset_volts", float)

    def sensors(self):
        """{(board, motor): CurrentSensor} of every motor the file lists; ConfigError for a board,
        motor or profile that does not exist."""
        found, motors = {}, self._file.section("motors")
        for board in motors:
            if board not in self._boards:
                raise ConfigError(f"{FILE}: motors.{board}: boards are {', '.join(self._boards)}")
            chosen = motors.section(board)
            for motor in chosen:
                if motor not in MOTORS:
                    raise ConfigError(f"{FILE}: motors.{board}.{motor}: motors are motor1, motor2")
                found[(board, motor)] = self._sensor(chosen, motor, f"motors.{board}.{motor}")
        return found

    def _sensor(self, chosen, motor, where):
        """The sensor of one motor: a profile's name, or a mapping that also has its own zero."""
        own = chosen.mapping[motor]
        choice = own if isinstance(own, dict) else {"profile": own}
        unknown = set(choice) - {"profile", "zero_volts"}
        if unknown or "profile" not in choice:
            raise ConfigError(f"{FILE}: {where} takes profile and zero_volts, got {own!r}")
        name, profiles = choice["profile"], self._file.section("profiles")
        if name not in tuple(profiles):
            raise ConfigError(f"{FILE}: {where}: profiles are {', '.join(profiles)}, got {name!r}")
        if "zero_volts" in choice:
            zero_volts = chosen.section(motor).value("zero_volts", float)
        else:
            zero_volts = profiles.section(name).value("zero_volts", float)
        step = self._volts_per_step
        per_amp = self._above_zero(f"profiles.{name}.volts_per_amp") * self._gain
        zero = (zero_volts * self._gain + self._offset) / step
        return CurrentSensor(name, round(zero, DIGITS), round(step / per_amp, DIGITS))

    def _above_zero(self, key):
        value = self._file.value(key, float)
        if not 0.0 < value < float("inf"):
            raise ConfigError(f"{FILE}: {key} must be above 0, got {value}")
        return value
