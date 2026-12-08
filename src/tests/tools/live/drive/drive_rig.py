"""The ROS side of DriveScript: publishes joy, listens to the stack, kills a node."""

import subprocess
import time

from graph.stack_observer import LATCHED
from rclpy.qos import qos_profile_sensor_data
from rover_msgs.msg import DriveState, WheelFeedback
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

FRESH = 0.5  # s, older data says nothing about the wheels


class DriveRig:
    """A node that spins elsewhere, wired to the names of live_stack.yaml.

    Example:
        rig = DriveRig(node, expected)
        rig.send(pad.frame())
    """

    def __init__(self, node, expected):
        self._node = node
        self._expected = expected
        self._frame = None
        self._seen = {}  # topic key -> (arrival, message)
        types = {
            "estop": (Bool, LATCHED),
            "state": (DriveState, LATCHED),
            "mode": (String, LATCHED),
            "effort": (JointState, qos_profile_sensor_data),
            "feedback": (WheelFeedback, qos_profile_sensor_data),
        }
        for key, (msg_type, qos) in types.items():
            node.create_subscription(
                msg_type,
                expected.topic(key).name,
                lambda m, key=key: self._seen.__setitem__(key, (time.monotonic(), m)),
                qos,
            )
        self._joy = node.create_publisher(Joy, expected.topic("joy").name, 10)
        self._request = node.create_publisher(Bool, expected.topic("estop_request").name, 10)
        self._arm = node.create_client(SetBool, expected.services["arm"]["name"])
        node.create_timer(1.0 / expected.drive["joy_rate"], self._stream)

    def _stream(self):
        if self._frame is not None:
            msg = Joy(axes=list(self._frame.axes), buttons=list(self._frame.buttons))
            msg.header.stamp = self._node.get_clock().now().to_msg()
            self._joy.publish(msg)

    def send(self, frame):
        self._frame = frame
        self._stream()

    def _last(self, key, fresh=None):
        arrived, msg = self._seen.get(key, (0.0, None))
        return None if fresh and time.monotonic() - arrived > fresh else msg

    def estop(self):
        msg = self._last("estop", fresh=2.0)
        return None if msg is None else msg.data

    def armed(self):
        msg = self._last("state", fresh=FRESH)
        return msg is not None and msg.armed

    def steer_mode(self):
        msg = self._last("mode")
        return None if msg is None else msg.data

    def efforts(self):
        msg = self._last("effort", fresh=FRESH)
        if msg is None:
            return {}
        by_joint = dict(zip(msg.name, msg.effort, strict=False))
        joints = {w: self._expected.drive_joint.format(wheel=w) for w in self._expected.wheels}
        return {w: by_joint[j] for w, j in joints.items() if j in by_joint}

    def speeds(self):
        msg = self._last("feedback", fresh=FRESH)
        valid = [] if msg is None else msg.modules
        return {m.wheel: m.drive_velocity for m in valid if m.flags & m.DRIVE_VALID}

    def arm(self, on):
        if self._arm.wait_for_service(timeout_sec=self._expected.drive["deadline"]):
            self._arm.call_async(SetBool.Request(data=on))

    def request_estop(self, on):
        self._request.publish(Bool(data=on))
        time.sleep(self._expected.drive["press"])

    def kill(self, name):
        subprocess.run(self._expected.drive["kill"][name], check=True)

    def wait(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        return True

    def pause(self, seconds):
        time.sleep(seconds)
