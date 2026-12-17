"""Today's board nodes as processes for the case books: board_sensor_node of rover_sensors and
board_actuator_node of rover_actuators, each with the settings file of its class, the values
configs/ gives it and the directions file of the package.

Example:
    with NodeProcess(sensor_argv("fr", config_hash=46956)):
        ...                                    # fr_sensor reads can/fr/rx
"""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import CONFIG, full
from rover_msgs.msg import CanFrame

SETTINGS = {"wheel": "wheels.yaml"}  # every other class: arm.yaml


def _file(package, board_class):
    share = Path(get_package_share_directory(package)) / "config"
    return full(share / SETTINGS.get(board_class, "arm.yaml"), directions=True)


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
    """The command line of <board>_sensor. params: -p values, config_hash for a wheel."""
    board_class = CONFIG.node(board).class_name
    return _argv(
        "rover_sensors",
        "board_sensor_node",
        f"{board}_sensor",
        [_file("rover_sensors", board_class)],
        params,
    )


def actuator_argv(board, **params):
    """The command line of <board>_actuator. A wheel also gets directions.yaml of its package,
    whose block of the node holds the invert of its motors."""
    board_class = CONFIG.node(board).class_name
    files = [_file("rover_actuators", board_class)]
    if board_class == "wheel":
        share = Path(get_package_share_directory("rover_actuators")) / "config"
        files.append(share / "directions.yaml")
    return _argv("rover_actuators", "board_actuator_node", f"{board}_actuator", files, params)


def can_frame(node_id, kind, data, stamp=(0, 0)):
    """A CanFrame as the driver publishes it on can/<board>/rx."""
    msg = CanFrame(node_id=node_id, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec, msg.header.stamp.nanosec = stamp
    return msg
