"""Judge the IMU and the position filter against ground truth (Gazebo or Unity).

Subscribes imu/data, odom (ground truth, odom = start pose, twist in base_footprint),
odometry/filtered and mobility/wheel_odom. Pairs by header stamp and reports:
  IMU    : rate, gyro z against the true yaw rate (RMS, correlation), accel z at rest, roll/pitch
  filter : vx, vy, wz against truth (RMS), final x/y/yaw error and the distance driven

  ros2 run rover_tests estimation_check.py [seconds=60]     with the stack running and driving
"""

import bisect
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


def ts(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Check(Node):
    def __init__(self):
        super().__init__("estimation_check")
        self.imu, self.gt, self.ekf, self.wb = [], [], [], []
        self.create_subscription(Imu, "imu/data", lambda m: self.imu.append(m), 200)
        self.create_subscription(Odometry, "odom", lambda m: self.gt.append(m), 200)
        self.create_subscription(Odometry, "odometry/filtered", lambda m: self.ekf.append(m), 200)
        self.create_subscription(Odometry, "mobility/wheel_odom", lambda m: self.wb.append(m), 200)


def nearest(times, t, tol):
    i = bisect.bisect_left(times, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(times) and abs(times[j] - t) <= tol:
            if best is None or abs(times[j] - t) < abs(times[best] - t):
                best = j
    return best


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float("nan")


def corr(a, b):
    n = len(a)
    if n < 3:
        return float("nan")
    ma, mb = sum(a) / n, sum(b) / n
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((x - mb) ** 2 for x in b))
    return (
        sum((x - ma) * (y - mb) for x, y in zip(a, b, strict=False)) / (sa * sb)
        if sa and sb
        else float("nan")
    )


def mean_and_scatter(v):
    m = sum(v) / len(v) if v else float("nan")
    return m, rms([x - m for x in v])


def paired(msgs, times, tol):
    """(message, index of the sample of times nearest its stamp) for every message that has one."""
    for m in msgs:
        j = nearest(times, ts(m.header), tol)
        if j is not None:
            yield m, j


def true_yaw_rate(gt, gt_t):
    """d/dt of the true yaw: a reference that does not come from an angular velocity."""
    yaw = [rpy(m.pose.pose.orientation)[2] for m in gt]
    out = [
        (gt_t[k], wrap(yaw[k + 1] - yaw[k - 1]) / (gt_t[k + 1] - gt_t[k - 1]))
        for k in range(1, len(gt) - 1)
        if gt_t[k + 1] > gt_t[k - 1]
    ]
    return [t for t, _ in out], [w for _, w in out]


def gyro_against(n, times, values, tol, what):
    """Compare the gyro's z with another yaw rate. Returns the correlation."""
    pairs = [(m.angular_velocity.z, values[j]) for m, j in paired(n.imu, times, tol)]
    a, b = [p[0] for p in pairs], [p[1] for p in pairs]
    c = corr(a, b)
    print(
        f"       gyro z vs {what}: correlation {c:+.3f}, "
        f"RMS difference {rms([x - y for x, y in pairs]):.4f} rad/s ({len(pairs)} pairs)"
    )
    return c


def imu_report(n, gt_t):
    it = [ts(m.header) for m in n.imu]
    span = it[-1] - it[0]
    print(
        f"IMU  : {len(it) / span if span > 0 else 0:.1f} Hz over {span:.1f} s, "
        f"frame {n.imu[0].header.frame_id}"
    )
    ok = gyro_against(n, *true_yaw_rate(n.gt, gt_t), 0.02, "d/dt of the true yaw") > 0.9
    if n.wb:
        wheels = [m.twist.twist.angular.z for m in n.wb]
        c = gyro_against(n, [ts(m.header) for m in n.wb], wheels, 0.02, "wheel-fitted yaw rate")
        ok = ok and c > 0.8
    at_rest, roll, pitch = [], [], []
    for m, j in paired(n.imu, gt_t, 0.02):
        g = n.gt[j]
        twist = g.twist.twist
        if abs(twist.linear.x) + abs(twist.linear.y) + abs(twist.angular.z) < 0.01:
            at_rest.append(m.linear_acceleration.z)
        ri, pi_, _ = rpy(m.orientation)
        rg, pg, _ = rpy(g.pose.pose.orientation)
        roll.append(math.degrees(wrap(ri - rg)))
        pitch.append(math.degrees(wrap(pi_ - pg)))
    if at_rest:
        mean = sum(at_rest) / len(at_rest)
        print(f"       accel z at rest: {mean:+.3f} m/s^2 (expect about +9.81)")
        ok = ok and abs(mean - 9.81) <= 0.3
    for name, values in (("roll", roll), ("pitch", pitch)):
        mean, scatter = mean_and_scatter(values)
        print(f"       IMU minus true {name}: mean {mean:+.3f} deg, scatter {scatter:.3f} deg")
    return ok


def filter_report(n, gt_t):
    if not n.ekf:
        print("filter: no odometry/filtered (is the filter running?)")
        return False
    errors = [[], [], []]
    for m, j in paired(n.ekf, gt_t, 0.02):
        est, true = m.twist.twist, n.gt[j].twist.twist
        errors[0].append(est.linear.x - true.linear.x)
        errors[1].append(est.linear.y - true.linear.y)
        errors[2].append(est.angular.z - true.angular.z)
    print(
        f"filter: {len(n.ekf)} messages; twist minus truth RMS: vx {rms(errors[0]):.3f} m/s, "
        f"vy {rms(errors[1]):.3f} m/s, wz {rms(errors[2]):.3f} rad/s"
    )
    last = n.ekf[-1]
    j = nearest(gt_t, ts(last.header), 0.05)
    if j is not None:
        xy = [(g.pose.pose.position.x, g.pose.pose.position.y) for g in n.gt]
        driven = sum(math.dist(a, b) for a, b in zip(xy, xy[1:], strict=False))
        true, est = n.gt[j].pose.pose, last.pose.pose
        off = math.hypot(est.position.x - true.position.x, est.position.y - true.position.y)
        yaw = math.degrees(wrap(rpy(est.orientation)[2] - rpy(true.orientation)[2]))
        print(
            f"        final position error {off:.3f} m after {driven:.2f} m driven "
            f"({100 * off / driven if driven > 0 else 0:.1f} %), yaw error {yaw:+.2f} deg"
        )
    return True


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    n = Check()
    end = time.monotonic() + secs
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    print(f"messages: imu/data {len(n.imu)}, odom {len(n.gt)}, odometry/filtered {len(n.ekf)}")
    ok = bool(n.imu and n.gt)
    if ok:
        gt_t = [ts(m.header) for m in n.gt]
        ok = imu_report(n, gt_t)
        ok = filter_report(n, gt_t) and ok
    print("CHECK:", "OK" if ok else "FAIL")
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1
