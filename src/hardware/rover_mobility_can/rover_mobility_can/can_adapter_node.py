"""The real rover: raw wheel counts to feedback, efforts to drive_command.

The electronics CAN nodes own the bus (docs/INTERFACE.md). Their own drive node must not run at the
same time, because it also publishes drive_command.

Steering zero, with the wheels straight:
    ros2 param set /can_adapter zero_steer all        (or fl, fr, bl, br)
The new offsets are logged, copy them into config/real.yaml.

backend: elec needs can_interfaces. dryrun only logs the commands and has no feedback, so the
controller stays in feedback_stale.
"""

import math

from rcl_interfaces.msg import SetParametersResult
from rover_drive_io.adapter import AdapterNode
from rover_drive_io.estop import subscribe_estop
from rover_drive_io.params import param
from rover_drive_io.topics import JOINTS, WHEELS
from rover_msgs.msg import WheelFeedback
from rover_ros_utils.params import guard_parameters
from rover_ros_utils.runner import run_node
from std_msgs.msg import Int8MultiArray

from rover_mobility_can.estimators import SteerEstimator, TickVelocity
from rover_mobility_can.protocol import (
    counts_to_rad,
    duty_to_dir_pwm,
    field,
    frame_has_data,
    shape_duty,
)

DEFAULTS = {
    "pwm_max": 127,
    "max_duty": 0.9,
    "deadband": 0.05,
    "steer.mag_counts_per_rev": 256.0,
    "steer.quad_counts_per_rev": 256.0,
    "steer.imu_scale": 2.0 * math.pi / 256.0,
    "steer.t_motor": 0.15,
    "drive.ticks_per_rev": 1024.0,
    "drive.counter_bits": 16,
    "drive.velocity_window": 0.1,
}
POSITIVE = (
    "pwm_max",
    "max_duty",
    "steer.mag_counts_per_rev",
    "steer.quad_counts_per_rev",
    "steer.t_motor",
    "drive.ticks_per_rev",
    "drive.counter_bits",
    "drive.velocity_window",
)
TOPICS = {
    "command_topic": "drive_command",
    "sensor_check_topic": "sensor_check_{w}",
    "limit_switch_topic": "ls_{w}",
    "feedback_topic": "encoder_data_{W}",
    "feedback_type": "MobilityData{W}",
}


class CanAdapterNode(AdapterNode):
    SOURCE = WheelFeedback.SOURCE_REAL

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
        self.order = [w.lower() for w in p("command_order", ["fr", "fl", "br", "bl"])]
        if sorted(self.order) != sorted(WHEELS):
            raise ValueError(f"command_order must list fl, fr, bl, br once each, got {self.order}")
        self._declare_checked(p)
        value = self._value
        self.pwm_max = int(value("pwm_max"))
        self.max_duty = float(value("max_duty"))
        self.deadband = {
            j: float(p(f"joints.{j}.deadband", float(value("deadband")))) for j in JOINTS
        }
        self.mag_cpr = float(value("steer.mag_counts_per_rev"))
        self.quad_cpr = float(value("steer.quad_counts_per_rev"))
        self.imu_scale = float(value("steer.imu_scale"))
        self.use = tuple(bool(p(f"steer.use_{s}", True)) for s in ("mag", "quad", "imu"))
        ekf = {
            "t_motor": float(value("steer.t_motor")),
            "q_diag": list(p("steer.q_diag", [0.001, 0.01])),
            "r_diag": list(p("steer.r_diag", [0.05, 0.02, 0.01])),
        }
        self.ticks_per_rev = float(value("drive.ticks_per_rev"))
        bits = int(value("drive.counter_bits"))
        window = float(value("drive.velocity_window"))
        self.mag_off = {w: float(p(f"wheels.{w}.mag_offset", 0.0)) for w in WHEELS}
        self.quad_off = {w: float(p(f"wheels.{w}.quad_offset", 0.0)) for w in WHEELS}
        self._check_values()

        self.est = {w: SteerEstimator(**ekf) for w in WHEELS}
        self.vel_est = {w: TickVelocity(bits, window, self.source_timeout) for w in WHEELS}
        self.z = dict.fromkeys(WHEELS)  # newest (absolute, quadrature, rate), rad and rad/s
        self.raw = dict.fromkeys(WHEELS)  # newest raw (absolute, quadrature) counts
        self.health = {w: [1, 1] for w in WHEELS}  # [mag_ok, imu_ok]
        self.limit = dict.fromkeys(WHEELS, 0)
        self.pending_zero = set()
        self.startup_guard = bool(p("startup_guard", True))
        self.seen = set()  # wheels that sent a non zero message
        self.zero_frames = dict.fromkeys(WHEELS, 0)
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
        guard_parameters(
            self,
            list(DEFAULTS),
            signed=("steer.imu_scale",),
            positive=POSITIVE,
            fixed=tuple(DEFAULTS) + ("backend", "command_order"),
        )

    def _value(self, name):
        return self.get_parameter(name).value

    def _check_values(self):
        if self.max_duty > 1.0:
            raise ValueError(f"parameter max_duty must not be above 1, got {self.max_duty}")
        if self.pwm_max < 1:
            raise ValueError("parameter pwm_max must be at least 1")
        for joint, value in self.deadband.items():
            if not 0.0 <= value < 1.0:
                raise ValueError(
                    f"parameter joints.{joint}.deadband must be in [0, 1), got {value}"
                )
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
        try:
            import can_interfaces.msg as cim
        except ImportError as e:
            raise RuntimeError(
                "can_interfaces not found. Build it from the electronics packages and source that "
                "workspace, or set can_adapter backend:=dryrun"
            ) from e
        self.drive_command = cim.DriveCommand
        self.cmd_pub = self.create_publisher(self.drive_command, topics["command_topic"], 10)
        subscribed = []
        for wheel in WHEELS:
            names = {"W": wheel.upper(), "w": wheel}
            kind = getattr(cim, topics["feedback_type"].format(**names), None)
            if kind is None:
                raise RuntimeError(f"can_interfaces has no message for wheel {wheel}")
            topic = topics["feedback_topic"].format(**names)
            self.create_subscription(kind, topic, lambda m, w=wheel: self.on_encoder(w, m), 10)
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
        now = self.get_clock().now()
        mag = field(msg, "explicit_mag", wheel)
        quad = field(msg, "explicit_quad", wheel)
        imu = field(msg, "explicit_imu", wheel)
        drive = field(msg, "drive_quad", wheel)
        if self.startup_guard and wheel not in self.seen:
            if not frame_has_data(mag, quad, imu, drive):
                self.zero_frames[wheel] += 1  # reported from step()
                return
            self.seen.add(wheel)
            self.get_logger().info(
                f"{wheel}: first non zero data after {self.zero_frames[wheel]} all zero messages"
            )
        got = []
        if mag is not None and quad is not None:
            self.raw[wheel] = (float(mag), float(quad))
            self.z[wheel] = (
                counts_to_rad(mag, self.mag_cpr, self.mag_off[wheel]),
                counts_to_rad(quad, self.quad_cpr, self.quad_off[wheel]),
                None if imu is None else float(imu) * self.imu_scale,
            )
            self.src_time[f"{wheel}_steer"] = now
            got.append(f"{wheel}_steer")
        if drive is not None:
            self.vel_est[wheel].add(now.nanoseconds * 1e-9, drive)
            self.src_time[f"{wheel}_drive"] = now
            got.append(f"{wheel}_drive")
        if got:
            self.new_data = True
            self.mark_new(got)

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
            value = int(msg.data[0])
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
            if self.raw[wheel] is None:
                self.get_logger().warn(f"{wheel}: no encoder data yet, zero ignored")
                continue
            mag, quad = self.raw[wheel]
            self.mag_off[wheel], self.quad_off[wheel] = mag, quad
            self.est[wheel].reset(0.0)
            self.z[wheel] = None
            self.get_logger().info(
                f"{wheel}: steering zeroed. Put in real.yaml: wheels.{wheel}: "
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

    def _estimate(self, wheel, dt, t):
        est = self.est[wheel]
        est.predict(dt)
        if self.z[wheel] is not None:
            mag_ok, imu_ok = self.health[wheel]
            trust = (self.use[0] and mag_ok, self.use[1], self.use[2] and imu_ok)
            est.update(self.z[wheel], trust)
            self.z[wheel] = None
        steer, drive = self.maps[f"{wheel}_steer"], self.maps[f"{wheel}_drive"]
        if est.initialised:
            self.pos[steer.joint] = steer.value(est.theta)
            self.vel[steer.joint] = steer.rate(est.theta_dot)
            self.var[steer.joint] = steer.scale**2 * float(est.P[0, 0])
        counter = self.vel_est[wheel]
        per_count = 2.0 * math.pi / self.ticks_per_rev
        rate = counter.rate(t)
        if rate is not None:
            self.vel[drive.joint] = drive.rate(rate * per_count)
        if counter.unwrapped is not None:
            self.drive_pos[drive.joint] = drive.rate(counter.unwrapped * per_count)

    def step(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_step is None else t - self.last_step
        self.last_step = t
        if dt < 0.0:
            for wheel in WHEELS:  # the clock jumped back: no wheel speed until two new samples
                self.vel.pop(f"{wheel}_drive", None)
        if self.pending_zero:
            self._apply_zero()
        self._warn_waiting()
        for wheel in WHEELS:
            self._estimate(wheel, dt, t)
        self.publish_feedback()
        self.send(self.current_effort())

    # -- actuation ------------------------------------------------------------------
    def commands(self, u):
        """(drive_dir, drive_pwm, steer_dir, steer_pwm), each in command_order."""
        out = ([], [], [], [])
        for wheel in self.order:
            for joint, (di, pi) in ((f"{wheel}_drive", (0, 1)), (f"{wheel}_steer", (2, 3))):
                effort = 0.0 if self._cut() else u[joint]
                duty = shape_duty(
                    self.maps[joint].cmd_sign * effort, self.deadband[joint], self.max_duty
                )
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
