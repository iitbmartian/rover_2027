"""The duty of the eight drive joints split into one message per wheel board. No ROS."""

import math

from rover_drive_joints.joint_names import JOINTS
from rover_node_kit.values.wheels import WHEELS


class WheelDuties:
    """The duty topic of each wheel and the two joints it carries, all eight checked first.

    A wheel board has its own duty topic, `hw/drive/{w}/duty` with {w} its name. A duty that is
    sent to three wheels and refused for the fourth drives the rover sideways, so the eight values
    are checked before any is sent: one missing, not finite or outside -1..1 sends none.

    Example:
        duties = WheelDuties("hw/drive/{w}/duty")
        duties.topics["fr"]                      # "hw/drive/fr/duty"
        problem = duties.problem(duty)           # duty: joint -> -1..1
        if not problem:
            for wheel, (names, values) in duties.split(duty).items(): ...
    """

    def __init__(self, template):
        if "{w}" not in template:
            raise ValueError(
                f"parameter duty_topic must hold {{w}}, the place of the wheel name: {template!r}"
            )
        self.topics = {w: template.replace("{w}", w) for w in WHEELS}

    @staticmethod
    def problem(duty):
        """Why the duty may not be sent, empty when all eight joints are there and in -1..1."""
        for joint in JOINTS:
            if joint not in duty:
                return f"no duty for {joint}"
            value = duty[joint]
            if not (isinstance(value, float | int) and math.isfinite(value) and abs(value) <= 1.0):
                return f"{joint} duty {value} is not a number in -1..1"
        return ""

    @staticmethod
    def split(duty):
        """wheel -> (joint names, duties) of its drive and steering joint."""
        return {
            w: (
                [f"{w}_drive", f"{w}_steer"],
                [float(duty[f"{w}_drive"]), float(duty[f"{w}_steer"])],
            )
            for w in WHEELS
        }
