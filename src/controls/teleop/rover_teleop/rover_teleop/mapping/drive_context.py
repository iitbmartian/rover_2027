"""The profile of the drive base. config/contexts/drive.yaml overrides what is here.

This is the only file of the mapping that knows what is driven; another subsystem adds its own.
"""

from rover_node_kit.node.topic_names import (
    CMD_VEL_TELEOP,
    ESTOP,
    ESTOP_REQUEST,
    STEER_AIM,
    STEER_MODE,
)
from rover_node_kit.values.rover_values import RoverValues

from rover_teleop.mapping.teleop_context import Gain, TeleopContext


class DriveContext:
    """Builds the drive profile, with the limits of rover_description/config/rover_limits.yaml.

    Example:
        context = DriveContext.make()
    """

    @staticmethod
    def make():
        """The profile as a TeleopContext."""
        shared = RoverValues.limits()
        limits = {k: shared[k] for k in ("max_speed", "max_yaw_rate", "max_spin_rate")}
        limits["max_steer_rate"] = 0.2618  # rad/s, ~15 deg/s, explicit mode
        return TeleopContext(
            gains={
                "speed": Gain("max_speed", scaled=True, boosted=True),
                "yaw": Gain("max_yaw_rate", scaled=True),
                "spin": Gain("max_spin_rate", scaled=True, boosted=True),
                "aim": Gain("max_steer_rate", jog=True),
            },
            mode_map={
                "ackermann": ("speed", "none", "yaw"),
                "crab": ("speed", "speed", "none"),
                "spot": ("none", "none", "spin"),
                "explicit": ("speed", "none", "aim"),
            },
            limits=limits,
            names={
                "cmd_topic": CMD_VEL_TELEOP,
                "frame_id": "base_footprint",
                "mode_topic": STEER_MODE,
                "aim_topic": STEER_AIM,
                "jog_topic": "mobility/steer_rate_cmd",
                "estop_topic": ESTOP,
                "request_topic": ESTOP_REQUEST,
            },
        )
