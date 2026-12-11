"""What the wheel tests share: the actuator nodes' files and duty commands."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rover_drive_joints.joint_names import JOINTS
from sensor_msgs.msg import JointState
from wheel_frames import HEARTBEAT, MOTORS, NODES, frame, motors  # noqa: F401

SHARE = Path(get_package_share_directory("rover_actuators"))
CONFIG = full(SHARE / "config" / "wheels.yaml")


def argv(board="fr", **params):
    """The command line of the actuator node of one wheel board, <board>_actuator."""
    executable = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    out = [str(executable / "board_actuator_node"), "--ros-args", "-r", f"__node:={board}_actuator"]
    out += ["--params-file", str(CONFIG)]
    for name, value in params.items():
        out += ["-p", f"{name}:={value}"]
    return out


def command(drive=(0.1, 0.2, 0.3, 0.4), steer=(-0.5, 0.6, -0.7, 0.8)):
    """Duty of the wheels fr, fl, br, bl, in one message: each wheel node reads its two joints.
    duty(command(), w) is the message of the topic hw/drive/<w>/duty."""
    values = {}
    for wheel, d, s in zip(NODES, drive, steer, strict=True):
        values[f"{wheel}_drive"], values[f"{wheel}_steer"] = d, s
    return JointState(name=list(JOINTS), effort=[float(values[j]) for j in JOINTS])


def duty(msg, wheel):
    """The two joints of `wheel` of an eight joint duty message, as drive_actuator sends them."""
    names = [f"{wheel}_drive", f"{wheel}_steer"]
    effort = [msg.effort[list(msg.name).index(n)] for n in names]
    return JointState(name=names, effort=effort)
