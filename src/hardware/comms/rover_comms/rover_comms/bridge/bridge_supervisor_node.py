"""Rover: restart the bridge when nothing comes from the base but its gateway still answers a ping.

Heartbeats and probe echoes both count: either one arriving shows that the bridge forwards, so an
operator PC without link_heartbeat does not get a healthy bridge restarted.
"""

import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rover_msgs.msg import LinkProbe
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import Empty

from rover_comms.bridge.supervisor import Commands, Supervisor
from rover_comms.heartbeat.silence import Silence
from rover_comms.topics import HEARTBEAT, HEARTBEAT_QOS, PROBE_ECHO, PROBE_QOS


class BridgeSupervisorNode(Node):
    def __init__(self, commands=None, **node_kwargs):
        super().__init__("bridge_supervisor", **node_kwargs)
        self.commands = commands or Commands()
        settings = RequiredSettings(self, "configs/comms/comms.yaml")
        # the base gateway's address, from site.yaml through the launch file
        self.peer = str(RequiredSettings(self, "configs/comms/site.yaml").read("peer_address"))
        self.command = list(settings.read("restart_command"))
        silent_after = float(settings.read("silent_after"))  # s
        cooldown = float(settings.read("cooldown"))  # s between restarts
        names = ["silent_after", "cooldown"]
        NodeParameters.guard(self, names, positive=names, fixed=names)
        if not self.peer or not self.command:
            raise ValueError("parameters peer_address and restart_command must not be empty")
        now = time.monotonic()
        self.silence, self.supervisor = Silence(now), Supervisor(silent_after, cooldown, now)
        self.create_subscription(Empty, HEARTBEAT, self.on_traffic, HEARTBEAT_QOS)
        self.create_subscription(LinkProbe, PROBE_ECHO, self.on_traffic, PROBE_QOS)
        self.create_timer(1.0, self.check, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_traffic(self, _):
        self.silence.heard(time.monotonic())

    def check(self):
        now = time.monotonic()
        # the ping only runs once a restart is possible at all, it takes up to a second
        if not self.supervisor.due(self.silence.age(now), now) or not self.commands.ping(self.peer):
            return
        self.supervisor.restarted(now)
        done = "done" if self.commands.restart(self.command) else "FAILED"
        self.get_logger().warn(f"bridge looks stuck, restart {done}: {' '.join(self.command)}")


def main():
    NodeProcess.run(BridgeSupervisorNode)
