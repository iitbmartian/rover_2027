"""The real rover: raw wheel counts to feedback, efforts to drive_command.

rover_can and rover_actuators own the bus (docs/INTERFACE.md). Every encoder_data sample is used, at
the time in its header. A set is complete when every wheel sent new data, and is then published at
once. The timer sends the commands, and publishes the feedback when no set completes.

Steering zero, with the wheels straight:
    ros2 param set /can_adapter zero_steer all        (or fl, fr, bl, br)
The new offsets are logged, copy them into config/real_drive.yaml.

backend: dryrun only logs the commands and has no feedback, so the controller stays in
feedback_stale.
"""

import math

from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import ClockType
from rclpy.qos import QoSProfile
from rclpy.time import Time
from rover_msgs.msg import DriveCommand, WheelEncoders, WheelFeedback
from rover_ros_utils.ages import fresh
from rover_ros_utils.estop import subscribe_estop
from rover_ros_utils.params import guard_parameters, param
from rover_ros_utils.runner import run_node
from rover_ros_utils.topics import JOINTS
from rover_ros_utils.wheels import CAN_ORDER, WHEELS, check_order
from std_msgs.msg import Int8MultiArray

from rover_actuators.adapter import AdapterNode
from rover_actuators.estimators import SteerEstimator, TickVelocity
from rover_actuators.motor import MOTORS
from rover_actuators.protocol import (
    PWM_FIELD_MAX,
    counts_to_rad,
    duty_to_dir_pwm,
    frame_has_data,
)

ENCODERS = MOTORS["encoders"]  # rover_description/config/rover_motors.yaml
DEFAULTS = {
    "pwm_max": PWM_FIELD_MAX,
    "steer.mag_counts_per_rev": ENCODERS["steer_mag_counts_per_rev"],
    "steer.quad_counts_per_rev": ENCODERS["steer_quad_counts_per_rev"],
    "steer.imu_scale": ENCODERS["steer_imu_scale"],
    "steer.t_motor": 0.15,
    "steer.q_period": 0.01,
    "drive.ticks_per_rev": ENCODERS["drive_ticks_per_rev"],
    "drive.counter_bits": 16,
    "drive.velocity_window": 0.1,
    "feedback_max_wait": 0.06,
    "max_stamp_offset": 0.5,
    "sensor_depth": 1000,
}
POSITIVE = (
    "pwm_max",
    "steer.mag_counts_per_rev",
    "steer.quad_counts_per_rev",
    "steer.t_motor",
    "steer.q_period",
    "drive.ticks_per_rev",
    "drive.counter_bits",
    "drive.velocity_window",
    "feedback_max_wait",
    "max_stamp_offset",
    "sensor_depth",
)
TOPICS = {
    "command_topic": "drive_command",
    "sensor_check_topic": "sensor_check_{w}",
    "limit_switch_topic": "ls_{w}",
    "feedback_topic": "encoder_data_{W}",
}


class CanAdapterNode(AdapterNode):
    # the gate of the duty (see AdapterNode): the same values as real_drive.yaml
    DEFAULT_START_EFFORT = 0.01
    DEFAULT_STOP_EFFORT = 0.005

    SOURCE = WheelFeedback.SOURCE_REAL
    DEADBAND = 0.05
    MAX_DUTY = 0.9

    def __init__(self, **node_kwargs):
        super().__init__(
            "can_adapter",
            default_rate=100.0,
            **node_kwargs,
            feedback_topic=TOPICS["feedback_topic"],
        )

        def p(name, default):
            return param(self, name, default)

        self.backend = p("backend", "elec")
        if self.backend not in ("elec", "dryrun"):
            raise ValueError(f"parameter backend must be elec or dryrun, got {self.backend!r}")
        self.order = check_order(p("command_order", list(CAN_ORDER)), "command_order")
        self._declare_checked(p)
        value = self._value
        self.pwm_max = int(value("pwm_max"))
        self.mag_cpr = float(value("steer.mag_counts_per_rev"))
        self.quad_cpr = float(value("steer.quad_counts_per_rev"))
        self.imu_scale = float(value("steer.imu_scale"))
        self.use = tuple(bool(p(f"steer.use_{s}", True)) for s in ("mag", "quad", "imu"))
        ekf = {
            "t_motor": float(value("steer.t_motor")),
            "q_diag": list(p("steer.q_diag", [0.001, 0.01])),
            "r_diag": list(p("steer.r_diag", [0.05, 0.02, 0.01])),
            "q_period": float(value("steer.q_period")),
        }
        self.ticks_per_rev = float(value("drive.ticks_per_rev"))
        bits = int(value("drive.counter_bits"))
        window = float(value("drive.velocity_window"))
        self.on_complete = bool(value("feedback_on_complete"))
        self.max_wait = float(value("feedback_max_wait"))
        self.max_stamp_offset = float(value("max_stamp_offset"))
        self.sensor_depth = int(value("sensor_depth"))
        self.mag_off = {w: float(p(f"wheels.{w}.mag_offset", 0.0)) for w in WHEELS}
        self.quad_off = {w: float(p(f"wheels.{w}.quad_offset", 0.0)) for w in WHEELS}
        self._check_values()

        self.est = {w: SteerEstimator(**ekf) for w in WHEELS}
        self.vel_est = {w: TickVelocity(bits, window, self.source_timeout) for w in WHEELS}
        # the parts (motor, sensor) a steering angle needs, and those a complete set needs
        needed = {"motor": self.use[1], "sensor": self.use[0] or self.use[2]}
        self.steer_parts = tuple(part for part, used in needed.items() if used)
        self.set_parts = {"motor", *self.steer_parts}  # the motor part also carries the drive
        self.part_ns = {w: {} for w in WHEELS}  # stamp of the newest sample of each part
        self.new_parts = set()  # (wheel, part) since the last complete set
        self.last_set = None  # when it was published
        self.est_time = dict.fromkeys(WHEELS)  # s, the time of the filter state
        self.raw_mag = dict.fromkeys(WHEELS)  # newest raw counts, for the steering zero
        self.raw_quad = dict.fromkeys(WHEELS)
        self.health = {w: [1, 1] for w in WHEELS}  # [mag_ok, imu_ok]
        self.limit = dict.fromkeys(WHEELS, 0)
        self.pending_zero = set()
        self.startup_guard = bool(p("startup_guard", True))
        self.seen = set()  # wheels that sent a non zero message
        self.zero_frames = dict.fromkeys(WHEELS, 0)
        self.late = 0  # samples dropped for their time stamp
        self.last_step = None
        self.estop = False
        self.estop_brake = bool(p("estop_brake", True))

        topics = {name: p(name, default) for name, default in TOPICS.items()}
        subscribe_estop(self, self.on_estop)
        p("zero_steer", "")
        self.add_on_set_parameters_callback(self._on_params)
        self.drive_command = None
        if self.backend == "elec":
            self._connect_elec(topics)
        else:
            self.get_logger().warn("backend = dryrun: commands are only logged, no feedback")
        self.create_timer(1.0 / self.rate, self.step)

    # -- parameters ------------------------------------------------------------
    def _declare_checked(self, p):
        for name, default in DEFAULTS.items():
            p(name, default)
        p("feedback_on_complete", True)
        guard_parameters(
            self,
            list(DEFAULTS),
            signed=("steer.imu_scale",),
            positive=POSITIVE,
            fixed=tuple(DEFAULTS) + ("backend", "command_order", "feedback_on_complete"),
        )

    def _value(self, name):
        return self.get_parameter(name).value

    def _check_values(self):
        if not 1 <= self.pwm_max <= PWM_FIELD_MAX:  # the wheel boards' pwm field is one byte
            raise ValueError(f"parameter pwm_max must be 1..{PWM_FIELD_MAX}")
        for kind, offsets in (("mag", self.mag_off), ("quad", self.quad_off)):
            for wheel, value in offsets.items():
                if not math.isfinite(value):
                    raise ValueError(f"parameter wheels.{wheel}.{kind}_offset must be finite")
        for joint, m in self.maps.items():
            for name in ("sign", "scale", "offset", "cmd_sign"):
                if not math.isfinite(getattr(m, name)):
                    raise ValueError(f"parameter joints.{joint}.{name} must be finite")

    # -- wiring ------------------------------------------------------------------
    def _connect_elec(self, topics):
        self.drive_command = DriveCommand
        self.cmd_pub = self.create_publisher(DriveCommand, topics["command_topic"], 10)
        # reliable and deep, so a burst that waits for this process is not thinned
        samples = QoSProfile(depth=self.sensor_depth)
        subscribed = []
        for wheel in WHEELS:
            names = {"W": wheel.upper(), "w": wheel}
            topic = topics["feedback_topic"].format(**names)
            self.create_subscription(
                WheelEncoders, topic, lambda m, w=wheel: self.on_encoder(w, m), samples
            )
            subscribed.append(topic)
            for key, callback in (
                ("sensor_check_topic", self.on_health),
                ("limit_switch_topic", self.on_limit),
            ):
                if topics[key]:
                    self.create_subscription(
                        Int8MultiArray,
                        topics[key].format(**names),
                        lambda m, w=wheel, f=callback: f(w, m),
                        10,
                    )
        self.get_logger().info(
            f"commands to {topics['command_topic']} in order {self.order}, feedback {subscribed}"
        )

    # -- feedback ----------------------------------------------------------------
    def on_encoder(self, wheel, msg):
        """One CAN frame of one wheel: the motor part, the sensor part, or both."""
        if not (msg.has_motor or msg.has_sensor):
            return
        now = self.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if abs(now - stamp) * 1e-9 > self.max_stamp_offset:
            # too old to act on, or from another clock: dropped, so a lasting fault stops the rover
            self.late += 1
            self.get_logger().warn(
                f"{wheel}: sample stamped {(now - stamp) * 1e-9:.2f} s from the node clock dropped "
                f"({self.late} so far)",
                throttle_duration_sec=5.0,
            )
            return
        stamp = min(stamp, now)  # a stamp just ahead of the clock would not count as fresh
        quad, drive = (msg.steer_quad, msg.drive_quad) if msg.has_motor else (None, None)
        mag, imu = (msg.steer_mag, msg.steer_rate) if msg.has_sensor else (None, None)
        if not self._started(wheel, (mag, quad, imu, drive)):
            return
        if mag is not None:
            self.raw_mag[wheel] = float(mag)
        if quad is not None:
            self.raw_quad[wheel] = float(quad)
        t = stamp * 1e-9
        self._filter(
            wheel,
            t,
            (
                None if mag is None else counts_to_rad(mag, self.mag_cpr, self.mag_off[wheel]),
                None if quad is None else counts_to_rad(quad, self.quad_cpr, self.quad_off[wheel]),
                self._steer_rate(wheel, imu),
            ),
        )
        parts = [p for p, has in (("motor", msg.has_motor), ("sensor", msg.has_sensor)) if has]
        for part in parts:
            self.part_ns[wheel][part] = stamp
            if part in self.set_parts:
                self.new_parts.add((wheel, part))
        got = []
        times = [self.part_ns[wheel].get(part) for part in self.steer_parts]
        if times and None not in times and any(part in self.steer_parts for part in parts):
            # as old as its oldest part, so the angle is dropped when either part stops
            self.src_time[f"{wheel}_steer"] = Time(
                nanoseconds=min(times), clock_type=ClockType.ROS_TIME
            )
            got.append(f"{wheel}_steer")
        if drive is not None:
            self.vel_est[wheel].add(t, drive)
            self.src_time[f"{wheel}_drive"] = Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME)
            got.append(f"{wheel}_drive")
        if got:
            self.new_data = True
            self.mark_new(got)
        if self.on_complete and len(self.new_parts) == len(WHEELS) * len(self.set_parts):
            self.new_parts.clear()
            self.last_set = self.get_clock().now()
            self._publish_state(self.last_set.nanoseconds * 1e-9)

    def _steer_rate(self, wheel, raw):
        """The rate sensor in rad/s, or None when there is none or the value is implausible."""
        if raw is None:
            return None
        rate = float(raw) * self.imu_scale
        if abs(rate) <= self.max_speed:
            return rate
        self.get_logger().warn(
            f"{wheel}: implausible steering rate {rate:g} rad/s dropped", throttle_duration_sec=5.0
        )
        return None

    def _started(self, wheel, values):
        """The startup guard: false until the wheel sent something that is not all zero."""
        if not self.startup_guard or wheel in self.seen:
            return True
        if not frame_has_data(*values):
            self.zero_frames[wheel] += 1  # reported from step()
            return False
        self.seen.add(wheel)
        self.get_logger().info(
            f"{wheel}: first non zero data after {self.zero_frames[wheel]} all zero messages"
        )
        return True

    def _filter(self, wheel, t, z):
        """Advance the steering filter to the time of the sample and use it."""
        est = self.est[wheel]
        if self.est_time[wheel] is not None:
            est.predict(t - self.est_time[wheel])  # nothing for a stamp that went backwards
        self.est_time[wheel] = t if self.est_time[wheel] is None else max(t, self.est_time[wheel])
        mag_ok, imu_ok = self.health[wheel]
        trust = (self.use[0] and mag_ok, self.use[1], self.use[2] and imu_ok)
        # the quadrature angle counts from power on, so a trusted absolute angle starts the filter
        if not est.initialised and trust[0] and z[0] is None:
            return
        est.update(z, trust)

    def module_health(self, wheel):
        if self.drive_command is None:
            return None  # dryrun: no sensor topics
        mag_ok, imu_ok = self.health[wheel]
        return bool(mag_ok), bool(imu_ok), bool(self.limit[wheel])

    def on_health(self, wheel, msg):
        if len(msg.data) >= 2:
            new = [int(msg.data[0]), int(msg.data[1])]
            if new != self.health[wheel]:
                self.get_logger().warn(f"{wheel}: sensor health mag={new[0]} imu={new[1]}")
            self.health[wheel] = new

    def on_limit(self, wheel, msg):
        if msg.data:
            value = int(any(msg.data[:2]))  # [left, right]
            if value and not self.limit[wheel]:
                self.get_logger().info(f"{wheel}: steering limit switch triggered")
            self.limit[wheel] = value

    # -- zero calibration --------------------------------------------------------
    def _on_params(self, params):
        for prm in params:
            if prm.name == "startup_guard":
                self.startup_guard = bool(prm.value)
                self.get_logger().info(f"startup_guard = {self.startup_guard}")
            if prm.name == "zero_steer" and prm.value:
                value = str(prm.value).lower()
                if value not in WHEELS + ("all",):
                    return SetParametersResult(successful=False, reason="use fl, fr, bl, br or all")
                self.pending_zero |= set(WHEELS) if value == "all" else {value}
        return SetParametersResult(successful=True)

    def _apply_zero(self):
        for wheel in sorted(self.pending_zero):
            mag, quad = self.raw_mag[wheel], self.raw_quad[wheel]
            if mag is None or quad is None:
                self.get_logger().warn(f"{wheel}: no encoder data yet, zero ignored")
                continue
            self.mag_off[wheel], self.quad_off[wheel] = mag, quad
            self.est[wheel].reset(0.0)
            self.get_logger().info(
                f"{wheel}: steering zeroed. Put in real_drive.yaml: wheels.{wheel}: "
                f"{{mag_offset: {mag:g}, quad_offset: {quad:g}}}"
            )
        self.pending_zero.clear()

    # -- tick ----------------------------------------------------------------------
    def _warn_waiting(self):
        waiting = [w for w in WHEELS if self.zero_frames[w] and w not in self.seen]
        if self.startup_guard and waiting:
            counted = ", ".join(f"{w} ({self.zero_frames[w]} messages)" for w in waiting)
            self.get_logger().warn(
                f"only all zero data so far from {counted}: these wheels are ignored. A wheel "
                "that really reads all zeros: nudge it, or set startup_guard false",
                throttle_duration_sec=5.0,
            )

    def _output(self, wheel, t):
        """The estimates of one wheel into the feedback state."""
        est = self.est[wheel]
        steer, drive = self.maps[f"{wheel}_steer"], self.maps[f"{wheel}_drive"]
        if est.initialised and f"{wheel}_steer" in self.src_time:
            self.pos[steer.joint] = steer.value(est.theta)
            self.vel[steer.joint] = steer.rate(est.theta_dot)
            self.var[steer.joint] = steer.scale**2 * float(est.P[0, 0])
        counter = self.vel_est[wheel]
        per_count = 2.0 * math.pi / self.ticks_per_rev
        rate = counter.rate(t)
        speed = None if rate is None else drive.rate(rate * per_count)
        if speed is None or not abs(speed) <= self.max_speed:
            # no valid speed now: do not publish an old or an implausible one as fresh
            self.vel.pop(drive.joint, None)
        else:
            self.vel[drive.joint] = speed
        if counter.unwrapped is not None:
            self.drive_pos[drive.joint] = drive.rate(counter.unwrapped * per_count)

    def _publish_state(self, t):
        for wheel in WHEELS:
            self._output(wheel, t)
        self.publish_feedback()

    def step(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.last_step is not None and t < self.last_step:
            for wheel in WHEELS:  # the clock jumped back: no wheel speed until two new samples
                self.vel.pop(f"{wheel}_drive", None)
        self.last_step = t
        if self.pending_zero:
            self._apply_zero()
        self._warn_waiting()
        # while complete sets arrive they are the feedback, one each
        if not (self.on_complete and fresh(now, self.last_set, self.max_wait)):
            self._publish_state(t)
        self.send(self.current_effort())

    # -- actuation ------------------------------------------------------------------
    def commands(self, u):
        """(drive_dir, drive_pwm, steer_dir, steer_pwm), each in command_order."""
        out = ([], [], [], [])
        for wheel in self.order:
            for joint, (di, pi) in ((f"{wheel}_drive", (0, 1)), (f"{wheel}_steer", (2, 3))):
                effort = 0.0 if self._cut() else u[joint]
                duty = self.duty(joint, self.maps[joint].cmd_sign * effort)
                direction, pwm = duty_to_dir_pwm(duty, self.pwm_max)
                out[di].append(direction)
                out[pi].append(pwm)
        return out

    def send(self, u):
        self.applied = {j: 0.0 if self._cut() else u[j] for j in JOINTS}
        drive_dir, drive_pwm, steer_dir, steer_pwm = self.commands(u)
        if self.drive_command is None:
            self.get_logger().info(
                f"drive_command (order {self.order}) drive {drive_dir} {drive_pwm} "
                f"steer {steer_dir} {steer_pwm}",
                throttle_duration_sec=1.0,
            )
            return
        msg = self.drive_command()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive_direction, msg.drive_pwm = drive_dir, drive_pwm
        msg.explicit_direction, msg.explicit_pwm = steer_dir, steer_pwm
        self.cmd_pub.publish(msg)

    def _cut(self):
        """With estop_brake the controller's braking effort passes, else an e-stop gives zero."""
        return self.estop and not self.estop_brake

    def on_estop(self, engaged):
        self.estop = engaged

    def stop_motors(self):
        for _ in range(3):
            self.send(dict.fromkeys(JOINTS, 0.0))


def main():
    run_node(CanAdapterNode, on_exit=CanAdapterNode.stop_motors)
