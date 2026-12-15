"""The signs of the four duty motors, for the three command topics of rover_actuators."""

import yaml


class LegacySigns:
    """Reads the sign of each duty motor from configs/arm/boards.yaml, the one place it is set.

    A sign of -1.0 turns the value of that motor for the old topics as an invert did.

    Example:
        signs = LegacySigns(ConfigFiles().path("arm/boards.yaml")).read()
        signs["wrist_l"]  # 1.0
    """

    MOTORS = ("wrist_l", "wrist_r", "base_1", "base_2")

    def __init__(self, path):
        self._path = path

    def read(self):
        """{motor: sign} of the four duty motors."""
        with open(self._path, encoding="utf-8") as file:
            motors = yaml.safe_load(file)["arm_boards"]["ros__parameters"]["motors"]
        return {motor: float(motors[motor]["sign"]) for motor in self.MOTORS}
