"""The subscriptions of the Hardware screen. With ros_link.py the only file here with rclpy.

The topics are the dashboard's (config/dashboard.yaml): CAN health of each bus, the heartbeat of
each board, the readings of the battery, the power box and each computer, and the verdicts of
rover_health.
"""

import re

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_msgs.msg import (
    BatteryReadings,
    BoardHeartbeat,
    CanHealth,
    ComputerReadings,
    PowerBoxReadings,
    Stm32BoardState,
)
from rover_node_kit.node.qos import LATCHED

from .hardware_data import DOMAINS, VERDICTS, BoardFlags

LIVE = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)  # hears any publisher


class HardwareLink:
    """Turns the messages of the dashboard's hardware topics into a HardwareBook. No decisions.

    topics: the `topics` table of the dashboard's settings. buses: the CAN buses to watch.
    boards: the board names. heartbeat: their topic with {board}, as the dashboard writes it.
    computers: name to topic, as {"pi": "health/computers/pi"}.

    Example:
        HardwareLink(node, book, topics, ("can0", "can1"), boards, "hw/{board}/health", computers)
    """

    def __init__(self, node, book, topics, buses, boards, heartbeat, computers):
        self._book = book
        for bus in buses:  # the dashboard names the drive bus; the others have the same form
            topic = topics["can_health"].replace("can0", bus)
            node.create_subscription(CanHealth, topic, self._on_bus(bus), LIVE)
        for board in boards:
            topic = heartbeat.format(board=board)
            node.create_subscription(BoardHeartbeat, topic, self._on_beat, LATCHED)
        for key in ("wrist", "base"):  # the STM32 boards with sensors
            node.create_subscription(Stm32BoardState, topics[key], self._on_state, LIVE)
        node.create_subscription(BatteryReadings, topics["battery"], self._on_battery, LIVE)
        node.create_subscription(PowerBoxReadings, topics["power_box"], self._on_power, LIVE)
        node.create_subscription(DiagnosticArray, topics["health_summary"], self._on_health, LIVE)
        for name, topic in computers.items():
            node.create_subscription(ComputerReadings, topic, self._on_computer(name), LIVE)

    def _on_bus(self, bus):
        def heard(msg):
            dropped = msg.kernel_dropped + msg.driver_kernel_dropped + msg.adapter_lost
            counters = (msg.error_frames, msg.driver_send_failed, dropped)
            boards = [(b.name, b.state, b.last_age) for b in msg.boards]
            self._book.bus(
                bus,
                msg.bus_state,
                msg.connected,
                msg.bus_load,
                counters,
                boards,
                msg.driver_alive,
                [int(x) for x in msg.unknown_can_ids],
            )

        return heard

    def _on_beat(self, msg):
        self._book.beat(
            msg.board,
            msg.ready,
            msg.reason,
            msg.last_age,
            msg.config_hash,
            msg.flags,
            msg.restarted,
        )

    def _on_state(self, msg):
        s = msg.sensors
        text = BoardFlags.sensors(s.magnetic_encoder_status, s.imu_ok, s.i2c_errors)
        self._book.sensors(msg.board, text)

    def _on_battery(self, msg):
        self._book.cells(msg.cell_voltages)

    def _on_power(self, msg):
        rails = zip(msg.rail_names, msg.rail_voltages, msg.rail_currents, strict=False)
        self._book.power_box(
            msg.temperature, msg.humidity, msg.buzzer_alarm, msg.wifi_rssi, list(rails)
        )

    @staticmethod
    def _bus_names(reason):
        """The summary says can and can_second where a person says can0 and can1."""
        for name, bus in DOMAINS.items():
            reason = re.sub(rf"\b{name}(?=[:,]| ok)", bus, reason)
        return reason

    def _on_health(self, msg):
        rows = []
        for status in msg.status:
            name = status.name.rsplit("/", 1)[-1]
            level = VERDICTS[min(ord(status.level), len(VERDICTS) - 1)]
            rows.append((DOMAINS.get(name, name), level, self._bus_names(status.message)))
        self._book.health(rows)

    def _on_computer(self, name):
        def heard(msg):
            self._book.computer(
                name,
                msg.cpu_temperature,
                msg.load_1m,
                msg.throttled,
                msg.under_voltage,
                msg.under_voltage_since_boot,
            )

        return heard
