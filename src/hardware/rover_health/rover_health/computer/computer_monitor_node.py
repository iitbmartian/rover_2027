"""Reads the computer this node runs on and publishes ComputerReadings, and logs a short line.

One process per computer. The `computer` parameter picks the entry of
configs/health/computers.yaml that names the computer and its CPU sensor. Every value comes from
configs/health/computers.yaml and configs/health/nodes/computer_monitor.yaml: a node started
without them stops and names the missing parameter.
"""

import time

from rclpy.node import Node
from rover_msgs.msg import ComputerReadings
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from std_msgs.msg import Header

from rover_health.computer.log_line import LogLine
from rover_health.computer.probes import ComputerProbes, ProbeRoot, ProbeSettings, SystemCommand
from rover_health.settings import SensorQos

SOURCE = "configs/health/computers.yaml and configs/health/nodes/computer_monitor.yaml"


class ComputerMonitorNode(Node):
    """Timer in, one reading out. Reading the computer is the job of ComputerProbes.

    Example:
        ros2 launch rover_health health.launch.py nodes:=computer_monitor computer:=pi
    """

    def __init__(self, **node_kwargs):
        super().__init__("computer_monitor", **node_kwargs)
        read = RequiredSettings(self, SOURCE).read
        self.computer = str(read("computer"))
        names, patterns = list(read("computer_names")), list(read("cpu_patterns"))
        if self.computer not in names or len(names) != len(patterns):
            raise ValueError(
                f"computer '{self.computer}' needs an entry in computer_names and cpu_patterns "
                f"of {SOURCE}; the names are {names}"
            )
        settings = ProbeSettings(
            patterns[names.index(self.computer)], float(read("command_timeout"))
        )
        self.probes = ComputerProbes(ProbeRoot(str(read("probe_root"))), SystemCommand(), settings)
        rate, self.log_period = float(read("rate")), float(read("log_period"))  # Hz, s
        self.frame_id = str(read("frame_id"))
        qos = SensorQos(int(read("qos_depth")), str(read("qos_reliability"))).profile()
        NodeParameters.guard(self, ["rate", "log_period", "command_timeout"], positive=("rate",))
        self.publisher = self.create_publisher(ComputerReadings, "computer_readings", qos)
        self.last_logged = None
        self.create_timer(1.0 / rate, self.on_timer)

    def on_timer(self):
        """Read the computer, publish it, and log a line when log_period has passed."""
        sample = self.probes.read()
        self.publisher.publish(self.message(sample))
        now = time.monotonic()
        if self.last_logged is None or now - self.last_logged >= self.log_period:
            self.last_logged = now
            self.get_logger().info(LogLine.of(self.computer, sample))

    def message(self, sample):
        """The ComputerReadings of a ComputerSample."""
        flags = sample.throttle
        return ComputerReadings(
            header=Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id),
            name=self.computer,
            cpu_temperature=float(sample.cpu_temperature),
            temperature_names=list(sample.temperature_names),
            temperatures=[float(v) for v in sample.temperatures],
            cpu_frequency=float(sample.cpu_frequency),
            throttled=bool(flags and flags.throttled),
            under_voltage=bool(flags and flags.under_voltage),
            under_voltage_since_boot=bool(flags and flags.under_voltage_since_boot),
            load_1m=float(sample.load_1m),
            memory_used=float(sample.memory_used),
            disk_used=float(sample.disk_used),
            uptime=float(sample.uptime),
            voltage_names=list(sample.voltage_names),
            voltages=[float(v) for v in sample.voltages],
        )


def main():
    NodeProcess.run(ComputerMonitorNode)


if __name__ == "__main__":
    main()
