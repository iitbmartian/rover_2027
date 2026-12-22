"""Reads the lines that the power box ESP32 serves over a WebSocket and publishes a reading.

Publishes PowerBoxStatus on power_box_readings: the current, the battery voltage, the temperature
and the humidity. The current and the battery voltage are moving averages over the last
`current_average_count` and `battery_average_count` packets. The rest of the packet is decoded and
kept for the link statistics, not published. Every value comes from configs/health/power_box.yaml
and configs/health/nodes/power_box_bridge.yaml: a node started without them stops and names the
missing parameter. A line that is not a good packet is counted and logged, never published. The box
is the server: the node connects to `url` and, after a drop, tries again with a growing wait.
"""

from rclpy.node import Node
from rover_msgs.msg import PowerBoxStatus
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import Header

from rover_health.power_box.box_link import BoxLink, BoxLinkSettings
from rover_health.power_box.current_sensor import CurrentSensor, CurrentSensorSettings
from rover_health.power_box.link_stats import LinkSettings, LinkStats
from rover_health.power_box.mapping import PacketMapper, RailSettings
from rover_health.power_box.moving_average import MovingAverage
from rover_health.power_box.packet import PacketDecoder, PacketError, PacketSettings
from rover_health.settings import SensorQos

SOURCE = "configs/health/power_box.yaml and configs/health/nodes/power_box_bridge.yaml"


class PowerBoxBridgeNode(Node):
    """WebSocket in, one reading out. The decoding and the mapping are in plain classes.

    Example:
        ros2 launch rover_health health.launch.py nodes:=power_box_bridge
    """

    def __init__(self, **node_kwargs):
        super().__init__("power_box_bridge", **node_kwargs)
        read = RequiredSettings(self, SOURCE).read
        self.decoder = PacketDecoder(self._packet_settings(read))
        self.mapper = PacketMapper(
            self._rails(read),
            self._sensor(read),
            MovingAverage(int(read("current_average_count"))),
            MovingAverage(int(read("battery_average_count"))),
        )
        self.link = LinkStats(LinkSettings(int(read("link_window")), float(read("rate_window"))))
        self.frame_id = str(read("frame_id"))
        self.refused = 0
        poll_rate = float(read("poll_rate"))  # Hz
        qos = SensorQos(int(read("qos_depth")), str(read("qos_reliability"))).profile()
        link = BoxLinkSettings(
            url=str(read("url")),
            reconnect_first=float(read("reconnect_first")),
            reconnect_max=float(read("reconnect_max")),
            reconnect_factor=float(read("reconnect_factor")),
            ping_interval=float(read("ping_interval")),
            ping_timeout=float(read("ping_timeout")),
        )
        names = ["poll_rate", "rate_window", "zero_volts", "sensitivity", "maximum_length"]
        start_only = [name for name in self.list_parameters([], 0).names if name != "use_sim_time"]
        NodeParameters.guard(
            self, names, positive=("poll_rate", "rate_window", "sensitivity"), fixed=start_only
        )  # every value is read once here: a change is refused, so the panel offers a restart
        self.power_box_pub = self.create_publisher(PowerBoxStatus, "power_box_readings", qos)
        self.box_link = BoxLink(link)
        self.box_link.start()
        self.was_connected = False
        self.get_logger().info(f"connecting to the power box at {link.url}")
        self.create_timer(1.0 / poll_rate, self.on_poll)

    @staticmethod
    def _packet_settings(read):
        return PacketSettings.of(
            prefix=str(read("packet_prefix")),
            version=int(read("packet_version")),
            separator=str(read("separator")),
            marker=str(read("marker")),
            names=tuple(read("field_names")),
            kinds=tuple(read("field_kinds")),
            scales=tuple(read("field_scales")),
            alarm_codes=tuple(int(code) for code in read("alarm_codes")),
            maximum_length=int(read("maximum_length")),
        )

    @staticmethod
    def _rails(read):
        return RailSettings(
            names=tuple(read("rail_names")),
            voltage_fields=tuple(read("rail_voltage_fields")),
            current_rail=str(read("current_rail")),
            current_field=str(read("current_field")),
            battery_rail=str(read("battery_rail")),
        )

    @staticmethod
    def _sensor(read):
        settings = CurrentSensorSettings(float(read("zero_volts")), float(read("sensitivity")))
        return CurrentSensor(settings)

    def on_poll(self):
        """Take every line that arrived, and report the link coming and going."""
        for data, arrived in self.box_link.lines():
            self.on_datagram(data, arrived)
        up = self.box_link.connected
        if up != self.was_connected:
            self.was_connected = up
            if up:
                self.get_logger().info("the power box link is up")
            else:
                self.get_logger().warn(f"the power box link is down: {self.box_link.last_error}")

    def on_datagram(self, data, now):
        """Decode one line that arrived at `now` (s, steady clock) and publish its readings."""
        try:
            packet = self.decoder.decode(data)
        except PacketError as why:
            self._refuse(why)
            return
        self.link.take(packet["sequence"], now)
        header = self._header()
        box = self.mapper.power_box(packet, self.link.loss)
        self.power_box_pub.publish(self._power_box(header, box))

    def _refuse(self, why):
        self.refused += 1
        self.get_logger().warn(
            f"refused a power box packet ({self.refused} so far): {why}",
            throttle_duration_sec=10.0,
        )

    def _header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id)

    @staticmethod
    def _power_box(header, values):
        return PowerBoxStatus(
            header=header,
            current=float(values.current),
            battery_voltage=float(values.battery_voltage),
            temperature=float(values.temperature),
            humidity=float(values.humidity),
        )

    def destroy_node(self):
        """Close the link, then the node."""
        self.box_link.stop()
        return super().destroy_node()


def main():
    NodeProcess.run(PowerBoxBridgeNode)


if __name__ == "__main__":
    main()
