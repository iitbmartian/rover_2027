"""can_doctor: the checklist of `rover can doctor`, from can/status or from the machine itself.

Run with `rover can doctor`, or `ros2 run rover_can can_doctor`. It reads the latched can/status
once; when nothing arrives it runs the machine checks (interface, controller, supply) itself and
says that the supervisor was not there. It prints one PASS, WARN or FAIL line with a fix each and
exits 1 when a check failed. It publishes nothing and sends nothing to the buses.
"""

import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_configs import ConfigLoader, LaunchFiles

from rover_can_supervisor.can_messages import StatusRows
from rover_can_supervisor.collectors.ports import CommandRunner, DiskFiles
from rover_can_supervisor.doctor.can_doctor import CanDoctor
from rover_can_supervisor.doctor.direct_rows import DirectRows
from rover_can_supervisor.required_value import RequiredValue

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


def settings_values(supervisor_file, node):
    """The settings of the supervisor file as a dict; the doctor watches every bus."""
    return RequiredValue.load(supervisor_file)[node]["ros__parameters"]


def read_status(topic, wait):
    """The rows of can/status, or None when no supervisor published one within `wait` seconds."""
    rclpy.init()
    listener = StatusListener(topic)
    try:
        end = time.monotonic() + wait
        while listener.rows is None and time.monotonic() < end:
            rclpy.spin_once(listener, timeout_sec=0.1)
        return listener.rows
    finally:
        listener.destroy_node()
        rclpy.shutdown()


def main():
    """Entry point of `ros2 run rover_can can_doctor`: prints the checklist, exits 1 on a FAIL."""
    names = LaunchFiles.can_file("topics")
    supervisor_file = LaunchFiles.can_file("supervisor_params")
    node = LaunchFiles.node_of(supervisor_file)
    topic = RequiredValue.of(RequiredValue.load(names), node, "status_topic", "names.yaml")
    blocks = RequiredValue.load(supervisor_file)
    wait = RequiredValue.of(blocks, node, "doctor_wait", "supervisor.yaml")
    rows = read_status(topic, wait)
    direct = rows is None  # no supervisor: the machine checks only
    if direct:
        driver_file = LaunchFiles.can_file("can_params")
        values = {**settings_values(supervisor_file, node), "driver_file": driver_file}
        rows = DirectRows(ConfigLoader().load(), names, values, CommandRunner(), DiskFiles()).rows()
    doctor = CanDoctor(node)
    verdicts = doctor.verdicts(rows, direct)
    print("\n".join(doctor.lines(verdicts)))
    sys.exit(doctor.exit_code(verdicts))
