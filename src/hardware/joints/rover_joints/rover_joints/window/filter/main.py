"""`ros2 run rover_joints calibrate_filter`: the filter window on the laptop, talking to the rover
over ROS. `rover calibrate filter` starts it."""

import argparse
import sys
import threading
from pathlib import Path

from rover_joints.window.ros.ros_wiring import RosWiring


def main(argv=None):
    parser = argparse.ArgumentParser(description="tune the steering filter of a wheel")
    parser.add_argument("--configs", required=True, help="the configs/ folder of the checkout")
    parser.add_argument("--wheel", choices=("fl", "fr", "bl", "br"), default="fl")
    args = parser.parse_args(argv)

    import rclpy

    from rover_joints.window.filter.filter_window import FilterWindow
    from rover_joints.window.qt import QtWidgets

    rclpy.init()
    wiring = RosWiring(Path(args.configs))
    app = QtWidgets.QApplication(sys.argv[:1])
    window = FilterWindow(wiring.filter_part, wiring.stop_all, wheel=args.wheel)
    thread = threading.Thread(target=wiring.spin, daemon=True)
    thread.start()
    window.show()
    code = app.exec_()
    wiring.stop_all()
    rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
