"""The parameters under motion: that every run of the arm joints has."""

from dataclasses import fields

from rover_node_kit.node.live_changes import LIVE, Checks

from rover_arm_control.motion.motion_run import MotionTimes


class MotionParameters:
    """The names, checks and values of a MotionTimes. Holds no state.

    Example:
        MotionParameters.times(lambda name: node.get_parameter(name).value).engage_timeout
    """

    NAMES = tuple(f"motion.{field.name}" for field in fields(MotionTimes))

    @classmethod
    def rows(cls):
        """{name: (kind, check)} for the ParameterTable of a node."""
        return {name: (LIVE, Checks.number(name, above=0.0)) for name in cls.NAMES}

    @classmethod
    def times(cls, value):
        """The MotionTimes. value: value(name) gives a parameter."""
        return MotionTimes(*(float(value(name)) for name in cls.NAMES))
