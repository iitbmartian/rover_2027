"""Stands in for the power box ESP32: serves one packet a second on a WebSocket, as the box does.

Every value comes from config/fake_power_box.yaml and the packet layout from
configs/health/power_box.yaml. The sequence counts up from the start, so the bridge sees a
steady link. The bridge connects to it as it does to the box. For bench checks and tests of
rover_health; it never touches hardware.
"""

import yaml
from rclpy.node import Node
from rover_configs import ConfigFiles
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess

from rover_fakes.power_box.box_server import BoxServer
from rover_fakes.power_box.packet_encoder import PacketEncoder

LAYOUT_FILE = "health/power_box.yaml"


class FakePowerBoxNode(Node):
    """Timer in, one line out to every client. The line is written by PacketEncoder.

    Example:
        ros2 run rover_fakes fake_power_box --ros-args \
            --params-file <share>/config/fake_power_box.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("fake_power_box", **node_kwargs)
        read = RequiredSettings(self, "config/fake_power_box.yaml of rover_fakes").read
        layout = self._layout()
        self.encoder = PacketEncoder(
            layout["packet_prefix"],
            layout["packet_version"],
            layout["field_names"],
            layout["field_kinds"],
            layout["field_scales"],
            layout["separator"],
            layout["marker"],
        )
        self.values = {name: float(read(f"value.{name}")) for name in layout["field_names"]}
        self.server = BoxServer(str(read("host")), int(read("port")), str(read("path")))
        rate = float(read("rate"))  # Hz
        NodeParameters.guard(self, ["rate"], positive=("rate",))
        self.sequence = int(read("first_sequence"))
        self.server.start()
        self.create_timer(1.0 / rate, self.send)

    @staticmethod
    def _layout():
        path = ConfigFiles().path(LAYOUT_FILE)
        with open(path, encoding="utf-8") as file:
            return yaml.safe_load(file)["power_box_bridge"]["ros__parameters"]

    def send(self):
        """Send the next packet to the clients."""
        self.values["sequence"] = self.sequence
        self.sequence += 1
        self.server.send(self.encoder.line(self.values))

    def destroy_node(self):
        """Close the server, then the node."""
        self.server.stop()
        return super().destroy_node()


def main():
    NodeProcess.run(FakePowerBoxNode)


if __name__ == "__main__":
    main()
