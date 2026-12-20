"""The parameters steer_filter.<wheel>.<key> of wheel_joints: the noise of each wheel's steering
filter and the record of how it was found. The values are in
configs/joints/mobility/calibration/filter.yaml."""

from rover_node_kit.node.live_changes import LIVE, Checks
from rover_node_kit.values.wheels import WHEELS

from rover_joints.wheels.steering.steer_filter import SteerFilterNoise

NOISE = ("q_angle", "q_rate", "r_encoder", "r_magnet", "r_rate")  # rad units
RECORD = ("status", "date", "method")
STATUSES = ("verified", "unverified")


class FilterParameters:
    """Holds no state.

    Example:
        rows = FilterParameters.rows()  # of the ParameterTable
        noise = FilterParameters.read("fr", get, has)
        noise.r_magnet
    """

    @staticmethod
    def names(wheel):
        """{key: parameter name} of one wheel's filter."""
        return {key: f"steer_filter.{wheel}.{key}" for key in (*NOISE, *RECORD)}

    @staticmethod
    def rows():
        """{parameter name: (LIVE, its check)} of every wheel's filter."""
        return {
            name: (LIVE, FilterParameters._check(name, key))
            for wheel in WHEELS
            for key, name in FilterParameters.names(wheel).items()
        }

    @staticmethod
    def _check(name, key):
        if key in NOISE:
            return Checks.number(name, above=0.0)
        if key == "status":
            return Checks.one_of(name, STATUSES)

        def text(value):
            return "" if isinstance(value, str) else f"{name}: {value!r} is not text"

        return text

    @staticmethod
    def read(wheel, get, has):
        """The SteerFilterNoise of the values that are set; one left out keeps the default of the
        wheel firmware. ValueError names a wrong parameter."""
        found = {}
        for key in NOISE:
            name = FilterParameters.names(wheel)[key]
            if not has(name):
                continue
            found[key] = float(get(name))
            why = FilterParameters._check(name, key)(found[key])
            if why:
                raise ValueError(f"parameter {why}")
        return SteerFilterNoise(**found)

    @staticmethod
    def verified(wheel, get, has):
        """Whether a person checked this wheel's filter."""
        name = FilterParameters.names(wheel)["status"]
        return has(name) and get(name) == "verified"
