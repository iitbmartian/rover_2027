"""`ros2 run rover_joints calibrate_sensors`: the sensor window on the laptop, talking to the
rover over ROS. `rover calibrate sensors` starts it."""

import argparse
import sys
import threading
from pathlib import Path

from rover_joints.window.ros.ros_wiring import RosWiring


def main(argv=None):
    parser = argparse.ArgumentParser(description="calibrate the sensors of a wheel")
    parser.add_argument("--configs", required=True, help="the configs/ folder of the checkout")
    parser.add_argument("--wheel", choices=("fl", "fr", "bl", "br"), default="fl")
    args = parser.parse_args(argv)

    import rclpy

    from rover_joints.window.qt import QtWidgets
    from rover_joints.window.sensors.sensor_window import SensorWindow

    rclpy.init()
    wiring = RosWiring(Path(args.configs))
    app = QtWidgets.QApplication(sys.argv[:1])
    window = SensorWindow(wiring.sensor_part, wiring.stop_all, wheel=args.wheel)
    thread = threading.Thread(target=wiring.spin, daemon=True)
    thread.start()
    window.show()
    code = app.exec_()
    wiring.stop_all()
    rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
