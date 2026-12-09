"""can_doctor: the checklist of `rover can doctor`, from can/status or from the machine itself.

Run with `rover can doctor`, or `ros2 run rover_can can_doctor`. It reads the latched can/status
once; when nothing arrives it runs the machine checks (interface, controller, supply) itself and
says that the supervisor was not there. It prints one PASS, WARN or FAIL line with a fix each and
exits 1 when a check failed. It publishes nothing and sends nothing to the buses.
"""

import sys
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_configs import ConfigLoader

from rover_can_supervisor.can_messages import StatusRows
from rover_can_supervisor.collectors.ports import CommandRunner, DiskFiles
from rover_can_supervisor.doctor.can_doctor import CanDoctor
from rover_can_supervisor.doctor.direct_rows import DirectRows

WAIT = 4.0  # s for the supervisor's latched status to arrive
LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class StatusListener(Node):
    """Keeps the newest can/status.

    Example:
        listener = StatusListener("can/status")
        rclpy.spin_once(listener, timeout_sec=0.1)
        listener.rows   # None until a status arrived
    """

    def __init__(self, topic):
        super().__init__("can_doctor")
        self.rows = None
        self.create_subscription(DiagnosticArray, topic, self._on_status, LATCHED)

    def _on_status(self, message):
        self.rows = StatusRows.of(message)


def settings_values(share):
    """The shipped can_supervisor.yaml as a dict of settings; the doctor watches every bus."""
    path = Path(share) / "config" / "can_supervisor.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))["can_supervisor"]["ros__parameters"]


def read_status(topic):
    """The rows of can/status, or None when no supervisor published one within WAIT seconds."""
    rclpy.init()
    listener = StatusListener(topic)
    try:
        end = time.monotonic() + WAIT
        while listener.rows is None and time.monotonic() < end:
            rclpy.spin_once(listener, timeout_sec=0.1)
        return listener.rows
    finally:
        listener.destroy_node()
        rclpy.shutdown()


def main():
    """Entry point of `ros2 run rover_can can_doctor`: prints the checklist, exits 1 on a FAIL."""
    share = get_package_share_directory("rover_can")
    names = Path(share) / "config" / "can_topics.yaml"
    topic = yaml.safe_load(names.read_text(encoding="utf-8"))["can_supervisor"]["ros__parameters"][
        "status_topic"
    ]
    rows = read_status(topic)
    direct = rows is None  # no supervisor: the machine checks only
    if direct:
        driver = Path(get_package_share_directory("rover_configs")) / "can" / "driver.yaml"
        values = {**settings_values(share), "driver_file": str(driver)}
        rows = DirectRows(ConfigLoader().load(), names, values, CommandRunner(), DiskFiles()).rows()
    doctor = CanDoctor("can_supervisor")
    verdicts = doctor.verdicts(rows, direct)
    print("\n".join(doctor.lines(verdicts)))
    sys.exit(doctor.exit_code(verdicts))
