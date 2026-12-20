"""The ROS side of the windows: one node, a RoverWheel and a session for each wheel, the stop."""

import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rover_configs import ConfigFiles
from std_srvs.srv import Trigger

from rover_joints.calibration.session.calibration_file import CalibrationFile
from rover_joints.calibration.session.rover_wheel import RoverWheel
from rover_joints.calibration.session.wheel_config import (
    BENCH_FILE,
    FILTER_FILE,
    NODE,
    SENSORS_FILE,
    WheelConfig,
)
from rover_joints.window.filter.filter_session import FilterSession
from rover_joints.window.ros.live_push import LivePush
from rover_joints.window.sensors.sensor_session import SensorSession
from rover_joints.window.session.save import Save
from rover_joints.window.session.wheel_part import WheelPart

STOP_WAIT = 2.0  # s for the Bench to say it stopped everything


class RosWiring:
    """configs: the configs/ folder of the checkout, where the calibration files are written.

    Example:
        wiring = RosWiring(Path("configs"))
        part = wiring.sensor_part("fl")      # for SensorWindow
        wiring.spin()                        # on a thread of its own
        wiring.stop_all()
    """

    def __init__(self, configs):
        self._files = ConfigFiles(share=None, checkout=configs)
        self._node = Node("calibration_window")
        self._push = LivePush(self._node, NODE)
        self._wheels = {}
        bench = yaml.safe_load(self._files.path(BENCH_FILE).read_text(encoding="utf-8"))["node"]
        self._stop = self._node.create_client(Trigger, bench["stop_all_service"])

    def spin(self):
        executor = MultiThreadedExecutor()
        executor.add_node(self._node)
        executor.spin()

    def sensor_part(self, name):
        """The WheelPart of the sensor window for this wheel."""
        config = WheelConfig.read(self._files, name)
        wheel = RoverWheel(self._node, config)
        self._wheels[name] = wheel
        file = CalibrationFile(self._files.path(SENSORS_FILE))
        save = Save(file, self._push, "sensors", "rover calibrate sensors")
        session = SensorSession(wheel, config.runs, file, save)
        return WheelPart(session, wheel.samples, config.numbers, config.steer_counts)

    def filter_part(self, name):
        """The WheelPart of the filter window for this wheel."""
        config = WheelConfig.read(self._files, name)
        wheel = RoverWheel(self._node, config)
        self._wheels[name] = wheel
        file = CalibrationFile(self._files.path(FILTER_FILE), "steer_filter", per_motor=False)
        save = Save(file, self._push, "steer_filter", "rover calibrate filter")
        session = FilterSession(wheel, config.runs, file, save)
        return WheelPart(session, wheel.samples, config.numbers, config.steer_counts)

    def stop_all(self):
        """Every wheel's motor, and every board of the Bench."""
        for wheel in self._wheels.values():
            wheel.stop()
        if self._stop.service_is_ready():
            self._stop.call_async(Trigger.Request())
