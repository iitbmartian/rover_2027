"""The ODrive boards' sensor and actuator nodes as processes for the case books:
board_sensor_node of rover_sensors and board_actuator_node of rover_actuators, each with arm.yaml,
the values configs/ gives it and, for the actuators, the directions file of the package.

Example:
    with NodeProcess(sensor_argv("shoulder")):
        ...                                    # shoulder_sensor reads can/shoulder/rx
"""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rover_msgs.msg import CanFrame


def _file(package, directions=False):
    share = Path(get_package_share_directory(package)) / "config"
    return full(share / "arm.yaml", directions=directions)


def _argv(package, program, name, files, params):
    exe = Path(get_package_prefix(package)) / "lib" / package / program
    out = [str(exe), "--ros-args", "-r", f"__node:={name}"]
    for path in files:
        out += ["--params-file", str(path)]
    for key, value in params.items():
        text = str(value).lower() if isinstance(value, bool) else value
        out += ["-p", f"{key}:={text}"]
    return out


def sensor_argv(board, **params):
    """The command line of <board>_sensor. params: -p values."""
    return _argv(
        "rover_sensors", "board_sensor_node", f"{board}_sensor", [_file("rover_sensors")], params
    )


def actuator_argv(board, **params):
    """The command line of <board>_actuator."""
    return _argv(
        "rover_actuators",
        "board_actuator_node",
        f"{board}_actuator",
        [_file("rover_actuators", directions=True)],
        params,
    )


def can_frame(node_id, kind, data, stamp=(0, 0)):
    """A CanFrame as the driver publishes it on can/<board>/rx."""
    msg = CanFrame(node_id=node_id, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
    return msg
