"""The subscriptions of the Hardware screen. With ros_link.py the only file here with rclpy.

The topics are the dashboard's (config/dashboard.yaml): CAN health of each bus, the heartbeat of
each board, the readings of the power box and each computer, the verdicts of rover_health, and
what the drive says (mobility/joint_health and mobility/state).
"""

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rover_msgs.msg import (
    BoardHeartbeat,
    CanHealth,
    ComputerReadings,
    DriveStatus,
    PowerBoxStatus,
    Stm32BoardState,
)
from rover_node_kit.node.qos import LATCHED

from .hardware_data import VERDICTS, BoardFlags, DriveVerdict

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
        node.create_subscription(PowerBoxStatus, topics["power_box"], self._on_power, LIVE)
        for domain in ("computers", "mobility"):
            topic = topics[f"health_{domain}"]
            node.create_subscription(DiagnosticArray, topic, self._on_verdict(domain), LIVE)
        node.create_subscription(DriveStatus, topics["drive_state"], self._on_drive, LATCHED)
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
        motors = [
            (m.encoder.count, m.magnetic_encoder.count, m.imu.gyro_rate)
            for m in (msg.motor1, msg.motor2)
        ]
        self._book.sensors(msg.board, BoardFlags.sensors(motors))

    def _on_power(self, msg):
        self._book.power_box(msg.temperature, msg.humidity)

    def _on_verdict(self, domain):
        def heard(msg):
            if msg.status:  # the domain first, then its parts
                top = msg.status[0]
                level = VERDICTS[min(ord(top.level), len(VERDICTS) - 1)]
                self._book.verdict(domain, level, top.message)

        return heard

    def _on_drive(self, msg):
        level, reason = DriveVerdict.of(msg.state, msg.reason)
        self._book.verdict("drive", level, reason)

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
