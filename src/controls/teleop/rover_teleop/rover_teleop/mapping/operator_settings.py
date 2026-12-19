from rover_node_kit.node.parameters import NodeParameters, RequiredSettings

SOURCE = "the config files of rover_teleop and configs/mobility/limits.yaml"
NAMES = (
    "cmd_topic",
    "frame_id",
    "mode_topic",
    "modes_topic",
    "mode_service",
    "aim_topic",
    "jog_topic",
    "brake_topic",
    "request_service",
    "context_topic",
    "arm_jog_topic",
    "arm_mode_topic",
    "arm_modes_topic",
    "arm_mode_service",
)
NUMBERS = (
    "update_rate",
    "idle_zeros",
    "release_zeros",
    "speed_scale_step",
    "speed_scale",
)
POSITIVE = NUMBERS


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
            fixed=("update_rate", "speed_scale", "idle_zeros", *NAMES),
        )
