from rover_node_kit.node.parameters import NodeParameters, RequiredSettings

SOURCE = "the config files of rover_teleop and rover_limits.yaml of rover_description"
NAMES = (
    "cmd_topic",
    "frame_id",
    "mode_topic",
    "modes_topic",
    "mode_service",
    "aim_topic",
    "jog_topic",
    "estop_topic",
    "request_service",
    "context_topic",
    "wrist_topic",
    "base_topic",
    "gripper_topic",
    "joint_topic",
)
NUMBERS = (
    "update_rate",
    "idle_zeros",
    "speed_scale_step",
    "speed_scale",
    "arm_speed_scale",
    "arm_ramp",
    "arm_stop_ramp",
)
POSITIVE = ("update_rate", "idle_zeros", "speed_scale_step", "speed_scale", "arm_speed_scale")


class OperatorSettings:
    """Reads the parameters every operator node needs, and refuses a bad or missing one by name.

    Nothing has a value in code: names and numbers come from the config files of this package, and
    the top values of the contexts from their `limits`. Names and the rates are fixed at start.

    Example:
        settings = OperatorSettings(node, (drive_context, arm_context))
        settings.names["cmd_topic"]  # "cmd_vel_teleop"
        settings.read("boost")  # another parameter of the files, or a ValueError naming it
    """

    def __init__(self, node, contexts):
        self.read = RequiredSettings(node, SOURCE).read
        self.names = {key: self.read(key) for key in NAMES}
        limits = [limit for context in contexts for limit in context.limits]
        for key in (*limits, *NUMBERS):
            self.read(key)
        NodeParameters.guard(
            node,
            [*limits, *NUMBERS],
            positive=POSITIVE,
            fixed=("update_rate", "speed_scale", "arm_speed_scale", "idle_zeros", *NAMES),
        )
