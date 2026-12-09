"""What the wheel tests share: the actuator node's files and duty commands."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rover_drive_joints.joint_names import JOINTS
from sensor_msgs.msg import JointState
from wheel_frames import HEARTBEAT, MOTORS, NODES, frame, motors  # noqa: F401

SHARE = Path(get_package_share_directory("rover_actuators"))
CONFIG = full(SHARE / "config" / "wheels.yaml")


def argv(**params):
    executable = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    out = [str(executable / "wheel_actuator_node"), "--ros-args", "--params-file", str(CONFIG)]
    # no estop node runs beside these tests: a silent e-stop has its own tests
    for name, value in {"estop_timeout": 0.0, **params}.items():
        out += ["-p", f"{name}:={value}"]
    return out


def command(drive=(0.1, 0.2, 0.3, 0.4), steer=(-0.5, 0.6, -0.7, 0.8)):
    """Duty of the wheels fr, fl, br, bl."""
    values = {}
    for wheel, d, s in zip(NODES, drive, steer, strict=True):
        values[f"{wheel}_drive"], values[f"{wheel}_steer"] = d, s
    return JointState(name=list(JOINTS), effort=[float(values[j]) for j in JOINTS])
