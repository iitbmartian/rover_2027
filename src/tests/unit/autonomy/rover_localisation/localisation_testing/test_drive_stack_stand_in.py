"""The quick comparison has no simulator, so it publishes what the drive stack would."""

import math

import pytest
from localisation_testing.compare import WHEEL_RADIUS, drive_stack_odometry
from rclpy.time import Time

pytestmark = pytest.mark.unit


def test_the_body_velocity_is_the_wheel_speed_along_the_steer_angle_without_a_turn():
    angle, speed = math.radians(25.0), 0.5
    msg = drive_stack_odometry(Time(seconds=3).to_msg(), angle, speed / WHEEL_RADIUS)
    twist = msg.twist.twist
    assert twist.linear.x == pytest.approx(speed * math.cos(angle))
    assert twist.linear.y == pytest.approx(speed * math.sin(angle))
    assert twist.angular.z == 0.0
    assert (msg.header.frame_id, msg.child_frame_id) == ("odom", "base_footprint")
    assert msg.header.stamp.sec == 3


def test_the_covariance_trusts_the_planar_motion_and_not_the_rest():
    c = drive_stack_odometry(Time().to_msg(), 0.0, 1.0).twist.covariance
    assert (c[0], c[7], c[35]) == (0.01, 0.01, 0.01)
    assert (c[14], c[21], c[28]) == (1e6, 1e6, 1e6)
