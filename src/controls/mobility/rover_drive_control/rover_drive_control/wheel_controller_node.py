"""Eight PID loops: wheel setpoints and wheel feedback to an effort u in [-1, 1] per joint.

Gains are the parameters steer.* and drive.*; one joint can override them, as fl_drive.kp.
With remote: true something else runs the loops. This node then only owns the gains and the
safety states, and publishes mobility/controller_config and mobility/controller_enable. The enable
is true while running and while braking on an e-stop: the loops elsewhere then keep holding the
wheels on the stopped setpoints that swerve_kinematics sends, and cut the effort only when it goes
false. When braking ends the enable is dropped for remote_reset_time, so those loops reset too.

Arming is refused while the wheel setpoints are moving: kinematics keeps ramping while disarmed, and
the loops would start at the full setpoint. With feedback fresh and the setpoints stale after having
been fresh (a dead kinematics node), the wheels are held still like on an e-stop (stale_brake). Not
with remote: true, where the loops elsewhere have no stopped setpoint to hold.
"""

import json

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rover_drive_adapter.joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_adapter.messages.feedback_subscription import FeedbackSubscription
from rover_drive_adapter.messages.joint_state_msg import JointStateMsg
from rover_node_kit.node.parameters import OVERRIDABLE, NodeParameters
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.node.topic_names import ARM_SRV, DIAGNOSTICS, EFFORT_CMD, SETPOINTS
from rover_node_kit.safety.estop_follower import EstopFollower
from rover_node_kit.safety.freshness import Freshness
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from rover_drive_control.arming import moving_joints, reset_window
from rover_drive_control.controller import WheelController
from rover_drive_control.pid import GAIN_FIELDS, PIDGains, check_gains

CONTROLLER_CONFIG = "mobility/controller_config"
CONTROLLER_ENABLE = "mobility/controller_enable"
STEER_DEFAULTS = PIDGains(kp=3.0, ki=1.0, kd=0.1, i_limit=0.3, d_filter_tau=0.01, deadzone=0.002)
DRIVE_DEFAULTS = PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
GAIN_PREFIXES = ("steer", "drive", *JOINTS)


class WheelControllerNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("wheel_controller", **OVERRIDABLE, **node_kwargs)
        rate = NodeParameters.read(self, "update_rate", 100.0)
        self.fb_timeout = NodeParameters.read(self, "feedback_timeout", 0.2)
        self.sp_timeout = NodeParameters.read(self, "setpoint_timeout", 0.3)
        self.armed = bool(NodeParameters.read(self, "auto_arm", False))
        self.remote = bool(NodeParameters.read(self, "remote", False))
        # on e-stop hold the wheels still with the motors, instead of only cutting the effort
        self.estop_brake = bool(NodeParameters.read(self, "estop_brake", True))
        self.hold = {}  # the setpoints held while braking
        # run the loops once per feedback message, instead of every tick on possibly old data
        self.sync = bool(NodeParameters.read(self, "sync_to_feedback", False))
        self.sync_max_dt = float(NodeParameters.read(self, "sync_max_dt", 0.25))
        self.stale_brake = bool(NodeParameters.read(self, "stale_brake", True))
        self.arm_max_speed = float(NodeParameters.read(self, "arm_max_speed", 0.05))  # rad/s
        self.reset_time = float(NodeParameters.read(self, "remote_reset_time", 0.1))  # s
        self.reset_until = None
        cos_scaling = bool(NodeParameters.read(self, "cos_scaling", True))
        steer_release = float(NodeParameters.read(self, "steer_release", 0.0))
        diagnostics_rate = NodeParameters.read(self, "diagnostics_rate", 5.0)
        numbers = ["update_rate", "feedback_timeout", "setpoint_timeout", "sync_max_dt"]
        numbers += ["steer_release", "diagnostics_rate", "arm_max_speed", "remote_reset_time"]
        NodeParameters.guard(
            self,
            numbers,
            positive=("update_rate", "diagnostics_rate", "feedback_timeout", "setpoint_timeout"),
            fixed=tuple(numbers),
        )
        self.dt = 1.0 / rate

        steer = self._gains("steer", STEER_DEFAULTS)
        drive = self._gains("drive", DRIVE_DEFAULTS)
        overrides = {}
        for joint in JOINTS:
            if NodeParameters.group(self, joint):
                base = steer if joint in STEER_JOINTS else drive
                overrides[joint] = self._gains(joint, base)
        self.ctl = WheelController(
            WHEELS,
            steer,
            drive,
            cos_scaling=cos_scaling,
            per_joint_gains=overrides,
            steer_release=steer_release,
        )
        self.add_on_set_parameters_callback(self._refuse_gain_changes)

        self.setpoints, self.sp_time, self.sp_rates = {}, None, {}
        self.pos, self.vel = {}, {}
        self.fb_time = {}  # joint -> when it last had a usable value
        self.fb_stamp = None
        self.last_ctl_time = None
        self.estop = False
        self.state = "init"
        self.last_u = dict.fromkeys(JOINTS, 0.0)

        self.create_subscription(JointState, SETPOINTS, self.on_setpoints, 10)
        FeedbackSubscription.create(self, self.on_feedback)
        EstopFollower(self, self.on_estop)
        self.create_service(SetBool, ARM_SRV, self.on_arm)
        self.effort_pub = self.create_publisher(JointState, EFFORT_CMD, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, DIAGNOSTICS, 10)
        self.create_timer(self.dt, self.step)
        if self.remote:
            self._start_remote()
        self.create_timer(1.0 / diagnostics_rate, self.publish_diagnostics)
        self.get_logger().info(f"wheel controller up, armed={self.armed}")

    def _start_remote(self):
        self.config_msg = String(data=json.dumps(self.ctl.config()))
        self.config_pub = self.create_publisher(String, CONTROLLER_CONFIG, LATCHED)
        self.enable_pub = self.create_publisher(Bool, CONTROLLER_ENABLE, 10)
        self.config_pub.publish(self.config_msg)
        # sent again, for a bridge that does not replay latched messages
        self.create_timer(1.0, lambda: self.config_pub.publish(self.config_msg))
        self.get_logger().info("remote mode: the wheel loops run elsewhere")

    def _gains(self, prefix, base):
        values = dict(vars(base))
        for key, value in NodeParameters.group(self, prefix).items():
            if key not in GAIN_FIELDS:
                raise ValueError(f"unknown gain parameter {prefix}.{key}")
            values[key] = float(value)
        gains = PIDGains(**values)
        check_gains(prefix, gains)
        return gains

    def _refuse_gain_changes(self, parameters):
        for p in parameters:
            if p.name.split(".")[0] in GAIN_PREFIXES and "." in p.name:
                return SetParametersResult(
                    successful=False, reason=f"parameter {p.name} is only read at start"
                )
        return SetParametersResult(successful=True)

    # -- inputs ------------------------------------------------------------
    def on_setpoints(self, msg):
        pos, vel, _ = JointStateMsg.to_dicts(msg)
        setpoints = {j: pos[j] for j in STEER_JOINTS if j in pos}
        setpoints.update({j: vel[j] for j in DRIVE_JOINTS if j in vel})
        self.sp_rates = {j: vel[j] for j in STEER_JOINTS if j in vel}
        self.setpoints, self.sp_time = setpoints, self.get_clock().now()

    def on_feedback(self, pos, vel, present, stamp):
        self.pos.update(pos)
        self.vel.update(vel)
        now = self.get_clock().now()
        for joint in present:
            self.fb_time[joint] = now
            if joint not in vel:
                self.vel.pop(joint, None)  # the loop then works the rate out itself
        self.fb_stamp = stamp if (stamp.sec or stamp.nanosec) else None
        if self.sync and not self.remote:
            self.step(from_feedback=True)

    def on_estop(self, engaged):
        if engaged != self.estop:
            self.estop = engaged
            self.get_logger().warn(f"e-stop {'ENGAGED' if engaged else 'released'}")

    def on_arm(self, request, response):
        if request.data and not self.armed and self._sp_fresh():
            moving = moving_joints(self.setpoints, DRIVE_JOINTS, self.arm_max_speed)
            if moving:
                response.success = False
                response.message = (
                    f"not armed: the wheel setpoints are moving ({moving[0]} "
                    f"{self.setpoints[moving[0]]:.2f} rad/s), stop the command first"
                )
                self.get_logger().warn(response.message)
                return response
        self.armed = request.data
        self.ctl.reset()
        response.success, response.message = True, f"armed={self.armed}"
        self.get_logger().info(response.message)
        return response

    # -- loop --------------------------------------------------------------
    def _sp_fresh(self):
        return Freshness.fresh(self.get_clock().now(), self.sp_time, self.sp_timeout)

    def _state(self):
        now = self.get_clock().now()
        # all eight joints, so one dead wheel stops all of them
        alive = all(Freshness.fresh(now, self.fb_time.get(j), self.fb_timeout) for j in JOINTS)
        if self.estop:
            # no braking without feedback or when disarmed, then the effort is cut
            return "braking" if self.estop_brake and self.armed and alive else "estop"
        if not self.armed:
            return "disarmed"
        if not alive:
            return "feedback_stale"
        if not self._sp_fresh():
            # they were there before: whoever sends them has died, so hold the wheels still
            held = self.stale_brake and not self.remote and self.sp_time is not None
            return "braking_stale" if held else "setpoints_stale"
        return "running"

    def _change_state(self, state):
        text = f"controller state: {self.state} -> {state}"
        if state == "running":
            self.get_logger().info(text)
            self.ctl.reset()  # fresh integrators every time the loops start again
            self.last_ctl_time = None
        else:
            self.get_logger().warn(text)
        if self.remote:
            until = reset_window(
                self.state, state, self.get_clock().now().nanoseconds * 1e-9, self.reset_time
            )
            if until is not None:
                self.reset_until = until
        if state in ("braking", "braking_stale"):
            self.ctl.reset()
            self.last_ctl_time = None
            # wheels stopped, steering where it is now
            self.hold = {j: self.pos[j] for j in STEER_JOINTS if j in self.pos}
            self.hold.update(dict.fromkeys(DRIVE_JOINTS, 0.0))
        self.state = state

    def _loop_dt(self):
        if self.fb_stamp is not None:
            now = self.fb_stamp.sec + self.fb_stamp.nanosec * 1e-9
        else:
            now = self.get_clock().now().nanoseconds * 1e-9
        dt = self.dt
        if self.last_ctl_time is not None:
            dt = min(self.sync_max_dt, max(1e-3, now - self.last_ctl_time))
        self.last_ctl_time = now
        return dt

    def step(self, from_feedback=False):
        state = self._state()
        if state != self.state:
            self._change_state(state)
        if self.remote:
            now = self.get_clock().now().nanoseconds * 1e-9
            resetting = self.reset_until is not None and now < self.reset_until
            self.enable_pub.publish(Bool(data=state in ("running", "braking") and not resetting))
            return
        if state not in ("running", "braking", "braking_stale"):
            u = dict.fromkeys(JOINTS, 0.0)
        else:
            if self.sync and not from_feedback:
                return  # hold the effort until the next measurement
            dt = self._loop_dt() if self.sync else self.dt
            if state != "running":
                u = self.ctl.update(self.hold, self.pos, self.vel, dt)
            else:
                u = self.ctl.update(self.setpoints, self.pos, self.vel, dt, self.sp_rates)
        stamp = self.fb_stamp if from_feedback and self.fb_stamp is not None else None
        self._send(u, stamp)

    def _send(self, u, stamp=None):
        self.last_u = u
        stamp = stamp or self.get_clock().now().to_msg()
        effort = [u.get(j, 0.0) for j in JOINTS]
        self.effort_pub.publish(JointStateMsg.make(stamp, JOINTS, effort=effort))

    def publish_diagnostics(self):
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        top = DiagnosticStatus(name="mobility/controller", hardware_id="mobility")
        top.level = DiagnosticStatus.OK if self.state == "running" else DiagnosticStatus.WARN
        top.message = self.state
        top.values = [
            KeyValue(key="armed", value=str(self.armed)),
            KeyValue(key="estop", value=str(self.estop)),
        ]
        array.status.append(top)
        for joint, (error, _, saturated) in self.ctl.status().items():
            status = DiagnosticStatus(name=f"mobility/{joint}", hardware_id="mobility")
            warn = saturated and self.state == "running"
            status.level = DiagnosticStatus.WARN if warn else DiagnosticStatus.OK
            status.message = "saturated" if saturated else "ok"
            status.values = [
                KeyValue(key="setpoint", value=f"{self.setpoints.get(joint, 0.0):.4f}"),
                KeyValue(key="error", value=f"{error:.4f}"),
                KeyValue(key="effort", value=f"{self.last_u.get(joint, 0.0):.3f}"),
            ]
            array.status.append(status)
        self.diag_pub.publish(array)

    def stop(self):
        """Leave no effort behind."""
        if self.remote:
            self.enable_pub.publish(Bool(data=False))
        else:
            self._send(dict.fromkeys(JOINTS, 0.0))


def main():
    NodeProcess.run(WheelControllerNode, on_exit=WheelControllerNode.stop)
