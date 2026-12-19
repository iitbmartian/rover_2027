"""The values of wheel_boards that a change rebuilds the node for."""

from dataclasses import dataclass

from rover_drive_joints.joint_names import JOINTS

from rover_drive_control.boards.wheel_parameters import DEPTHS, TOPIC_KEYS, WheelParameterTable

JOINT_VALUES = ("cmd_sign", "read_sign", "read_scale")


@dataclass(frozen=True)
class WheelBoardSettings:
    """The source, depths, topics and wheel map, and the signs and scales of the joints.

    Example:
        settings = WheelBoardSettings.read(get, joints)
        settings.topics["command"].replace("{w}", "fr")
    """

    source: str
    require_health: bool
    state_depth: int
    command_depth: int
    topics: dict
    steer_motor: str
    drive_motor: str
    cmd_sign: dict
    read_sign: dict
    read_scale: dict

    @classmethod
    def read(cls, get, joints):
        """Read and check. get(name) is a value that must be set; joints is {name: value} of the
        parameters under joints, where a value left out is 1. ValueError names the parameter."""
        names = ["feedback_source", "require_health", *DEPTHS]
        names += [f"topics.{key}" for key in TOPIC_KEYS]
        names += ["wheel.steer_motor", "wheel.drive_motor"]
        values = {name: get(name) for name in names}
        of_joints = {
            key: {joint: joints.get(f"{joint}.{key}", 1.0) for joint in JOINTS}
            for key in JOINT_VALUES
        }
        for key, found in of_joints.items():
            values.update({f"joints.{joint}.{key}": value for joint, value in found.items()})
        cls._check(values)
        return cls(
            source=values["feedback_source"],
            require_health=values["require_health"],
            state_depth=int(values["state_depth"]),
            command_depth=int(values["command_depth"]),
            topics={key: values[f"topics.{key}"] for key in TOPIC_KEYS},
            steer_motor=values["wheel.steer_motor"],
            drive_motor=values["wheel.drive_motor"],
            **{key: {j: float(v) for j, v in found.items()} for key, found in of_joints.items()},
        )

    @staticmethod
    def _check(values):
        table = WheelParameterTable.build()
        reasons = [table.rows[name][1](value) for name, value in values.items()]
        why = next(filter(None, reasons), "") or WheelParameterTable.problem(values)
        if why:
            raise ValueError(f"parameter {why}")
