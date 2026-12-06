"""Rover: restart the bridge when the heartbeat is silent but the base still answers a ping."""

import subprocess
import time

from rclpy.node import Node
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from std_msgs.msg import Empty

from rover_comms.link_heartbeat_node import BEST_EFFORT
from rover_comms.logic import Silence, Supervisor
from rover_comms.topics import HEARTBEAT


def ping(host):
    """True when the host answers one ping."""
    try:
        return (
            subprocess.run(
                ["ping", "-c", "1", "-W", "1", host], capture_output=True, timeout=3
            ).returncode
            == 0
        )
    except (OSError, subprocess.TimeoutExpired):
        return False


def restart(command):
    try:
        return subprocess.run(command, capture_output=True, timeout=30).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


class BridgeSupervisorNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("bridge_supervisor", **node_kwargs)
        declare = self.declare_parameter
        self.peer = str(
            declare("peer_address", "").value
        )  # the base station's address on the radio
        self.command = list(
            declare("restart_command", ["systemctl", "restart", "rover-bridge"]).value
        )
        silent_after = float(declare("silent_after", 10.0).value)  # s
        cooldown = float(declare("cooldown", 60.0).value)  # s between restarts
        names = ["silent_after", "cooldown"]
        guard_parameters(self, names, positive=names, fixed=names)
        if not self.peer:
            raise ValueError("parameter peer_address is needed: the address that is pinged")
        now = time.monotonic()
        self.silence, self.supervisor = Silence(now), Supervisor(silent_after, cooldown, now)
        self.create_subscription(
            Empty, HEARTBEAT, lambda _: self.silence.heard(time.monotonic()), BEST_EFFORT
        )
        self.create_timer(1.0, self.check)
        self.get_logger().info("started")

    def check(self):
        now = time.monotonic()
        age = self.silence.age(now)
        # the ping only runs once the silence is long enough, it takes up to a second
        if age < self.supervisor.silent_after or not self.supervisor.should_restart(
            age, ping(self.peer), now
        ):
            return
        self.supervisor.restarted(now)
        ok = restart(self.command)
        self.get_logger().warn(
            f"bridge looks stuck, restart {'done' if ok else 'FAILED'}: {' '.join(self.command)}"
        )


def main():
    run_node(BridgeSupervisorNode)
