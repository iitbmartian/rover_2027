"""Check a running stack: mobility/wheel_feedback and its joint_states mirror agree.

Pairs the two by stamp, and reports per wheel how often each flag is set. Exits with 1 if a pair
differs or no pair was seen.

    ros2 run rover_tests check_wheel_feedback.py [seconds]
"""

import collections
import sys
import time

import rclpy
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_drive_adapter.messages.wheel_feedback_msg import WheelFeedbackMsg
from rover_msgs.msg import WheelFeedback, WheelModuleState
from rover_node_kit.node.topic_names import JOINT_STATES, WHEEL_FEEDBACK
from sensor_msgs.msg import JointState

FLAGS = (
    "STEER_VALID",
    "DRIVE_VALID",
    "STEER_NEW",
    "DRIVE_NEW",
    "HEALTH_REPORTED",
    "MAG_OK",
    "IMU_OK",
    "LIMIT_SWITCH",
)


def stamp_of(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


def same(feedback, mirror):
    """Both give the controller the same angles and speeds."""
    pos, vel, _ = WheelFeedbackMsg.to_dicts(feedback)
    mirror_pos, mirror_vel, _ = JointStateMsg.to_dicts(mirror)
    return (
        pos == {j: v for j, v in mirror_pos.items() if j.endswith("_steer")} and vel == mirror_vel
    )


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init()
    node = rclpy.create_node("check_wheel_feedback")
    feedback, mirror = {}, {}
    node.create_subscription(
        WheelFeedback, WHEEL_FEEDBACK, lambda m: feedback.update({stamp_of(m): m}), 100
    )
    node.create_subscription(
        JointState, JOINT_STATES, lambda m: mirror.update({stamp_of(m): m}), 100
    )
    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    pairs = [(feedback[s], mirror[s]) for s in feedback if s in mirror]
    wrong = sum(not same(f, m) for f, m in pairs)
    counts = collections.defaultdict(collections.Counter)
    for msg in feedback.values():
        for module in msg.modules:
            counts[module.wheel]["messages"] += 1
            for name in FLAGS:
                counts[module.wheel][name] += bool(module.flags & getattr(WheelModuleState, name))
    for wheel, count in sorted(counts.items()):
        total = count["messages"]
        print(wheel, " ".join(f"{n}={100 * count[n] // total}%" for n in FLAGS))
    print(f"{len(pairs)} pairs, {wrong} differ")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if pairs and not wrong else 1
