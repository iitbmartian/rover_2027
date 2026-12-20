"""The shoulder and the elbow of the real arm: ODrive turns to joint states, joint commands to axis
commands.

Run with `ros2 launch rover_joints arm_joints.launch.py`; every value is in configs/joints/arm/.
Nothing else knows about turns, gear ratios, signs and zeros, or about how an ODrive starts.

Command: arm/joint_cmd holds a position and a speed for each joint. A NaN position asks for velocity
control, a finite one for position control with the speed as feed forward (ArmJoint). A joint at
rest sits on its mechanical brake with the ODrive idle. A command takes it into closed loop
(OdriveAxis); hold_time after the last one that moves it goes back to rest. The brake, an axis that
is not ready and a joint that does not follow stop it, and it waits for a zero command: no position,
speed 0.

Joint states: arm/joint_states goes out with each reading of an ODrive and holds every joint whose
zero is known and whose reading is fresh. arm/set_zero sets a zero. arm/joint_health says for each
joint what it does and why it does not do more.

Every value changes while the node runs (ArmJointsTable). A live one applies at once: new gains go
to the ODrive with the next message, into its memory only. A restart one rebuilds the parts once,
restart_delay after the first change: both axes are told to go idle first, the zeros are gone, and
nothing moves until a zero command arrives.
"""

import math

from rclpy.node import Node
from rclpy.time import Time
from rover_msgs.srv import ArmSetZero
from rover_node_kit.node.live_changes import RestartRun, ZeroWait
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from sensor_msgs.msg import JointState

from rover_joints.arm.arm_health import ArmHealth
from rover_joints.arm.arm_joint import ArmJoint, JointCommand, JointReading
from rover_joints.arm.arm_links import ArmLinks
from rover_joints.arm.arm_parameters import JOINTS, ArmJointsTable, ArmSettings
from rover_joints.arm.odrive.axis_gains import GainSender
from rover_joints.arm.odrive.odrive_axis import AxisCommand, AxisReport, OdriveAxis
from rover_joints.common.board_gate import BoardGate


class ArmJointsNode(Node):
    """The node arm_joints.

    Example:
        node = ArmJointsNode()   # settings: configs/joints/arm/
        rclpy.spin(node)
    """

    SETTINGS_FILE = "configs/joints/arm/arm.yaml and calibration/zero.yaml"

    def __init__(self, **node_kwargs):
        super().__init__("arm_joints", **node_kwargs)
        table = ArmJointsTable.build()
        read = RequiredSettings(self, self.SETTINGS_FILE).read
        values = {name: read(name) for name in table.rows}
        why = table.refusal(values, {})
        if why:
            raise ValueError(f"parameter {why}")
        self.settings = ArmSettings(lambda name: self.get_parameter(name).value)
        self.brake = False
        self._said = {}  # joint -> the mode and reason logged last
        self._states = self.create_publisher(JointState, "arm/joint_states", 10)
        self._health = ArmHealth(self)
        self._install(*self._make_parts())
        self.create_subscription(JointState, "arm/joint_cmd", self.on_command, 10)
        BrakeFollower(self, self.on_brake)
        self.create_service(ArmSetZero, "arm/set_zero", self.on_set_zero)
        self._timer = self.create_timer(1.0 / self.settings.number("update_rate"), self.step)
        self._report = self.create_timer(self.settings.number("health_period"), self.report)
        self._restart = RestartRun(self._to_rest, self._rebuild, ZeroWait())
        self.live = LiveParameters(
            self, table, self._apply, self._run_restart, self.settings.number("restart_delay")
        )
        self.get_logger().info("arm joints up, at rest")

    # -- parts ----------------------------------------------------------------------
    def _make_parts(self):
        """(joints, names, links) made from the parameters now. A failure leaves nothing behind."""
        settings = self.settings
        joints = {}
        for name in JOINTS:
            axis = OdriveAxis(settings.numbers(), GainSender(settings.gains(name)))
            joints[name] = ArmJoint(axis, settings.zero(name), settings.rules(name))
        names = {name: self.settings.value(f"joints.{name}.joint") for name in JOINTS}
        return joints, names, ArmLinks(self, settings, self.on_state, self.on_health)

    def _install(self, joints, names, links):
        self.joints, self.names, self.links = joints, names, links
        self.gate = BoardGate(True, self.settings.number("health_timeout"))
        self._stamps = {}  # joint -> the stamp of its newest reading, ns

    def _seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # -- input ------------------------------------------------------------------------
    def on_command(self, msg):
        """A position and a speed for each joint named; a missing position is NaN."""
        now = self._seconds()
        for name, joint in self.joints.items():
            if self.names[name] not in msg.name:
                continue
            i = msg.name.index(self.names[name])
            if i >= len(msg.velocity):
                continue
            position = msg.position[i] if i < len(msg.position) else math.nan
            joint.command(JointCommand(msg.velocity[i], position), now)

    def on_brake(self, engaged):
        """Follow the brake; engaging it acts at once."""
        changed, self.brake = engaged != self.brake, engaged
        if changed and engaged:
            self.step()

    def on_health(self, msg, joint):
        """A board's heartbeat report."""
        self.gate.take(msg, self._seconds())

    def on_state(self, msg, joint):
        """The numbers of one axis. Its estimates count once, with the time of their frame."""
        arm_joint = self.joints[joint]
        arm_joint.axis.heard(
            AxisReport(msg.axis_error, msg.axis_state, msg.procedure_result, msg.position_estimate)
        )
        stamp = msg.estimate_stamp.sec * 10**9 + msg.estimate_stamp.nanosec
        if stamp == 0 or stamp == self._stamps.get(joint):
            return
        self._stamps[joint] = stamp
        reading = JointReading(msg.position_estimate, msg.velocity_estimate, stamp * 1e-9)
        if arm_joint.read(reading):
            arm_joint.lock("the ODrive was silent, set the zero again")
            self.get_logger().warn(
                f"{joint}: the ODrive was silent and may have restarted: no zero"
            )
        self._publish_states(stamp)

    def on_set_zero(self, request, response):
        """arm/set_zero: the angle the joints named stand at now."""
        named = [request.joint] if request.joint else list(JOINTS)
        said = []
        for name in named:
            why, angle = f"no joint {name}, one of {', '.join(JOINTS)}", math.nan
            if name in self.joints:
                pose = self.settings.number(f"joints.{name}.zero.pose")
                angle = float(request.angle[0]) if len(request.angle) else pose
                why = self._problem(name) or self.joints[name].set_zero(angle)
            if why:
                response.success, response.message = False, "; ".join([*said, f"{name}: {why}"])
                return response
            said.append(f"{name} stands at {angle:.4f} rad")
        response.success, response.message = True, "; ".join(said)
        self.get_logger().info(f"zero set: {response.message}")
        return response

    # -- output -----------------------------------------------------------------------
    def _problem(self, name):
        """Why the axis of a joint cannot be used now, empty when it can."""
        now, joint = self._seconds(), self.joints[name]
        board = self.settings.value(f"joints.{name}.board")
        if joint.reading.stamp == -math.inf:
            return f"nothing heard of board {board}"
        if not self.gate.open(board, now):
            return f"board {board} is not ready"
        if not now - joint.reading.stamp <= self.settings.number("estimate_timeout"):
            return f"no new position of board {board}"
        if not math.isfinite(joint.reading.turns):
            return "the ODrive does not know its position"
        return ""

    def step(self):
        """One period: each axis gets its command, when it has one."""
        now = self._seconds()
        for name, joint in self.joints.items():
            command = joint.step(not self._problem(name), self.brake, now)
            if command is not None:
                self.links.send(name, command)
            said = (joint.mode, joint.reason)
            if self._said.get(name) != said:
                self._said[name] = said
                self.get_logger().info(f"{name}: {': '.join(filter(None, said))}")
                self.report()

    def report(self):
        """Publish arm/joint_health."""
        joints = {self.names[name]: joint for name, joint in self.joints.items()}
        problems = {self.names[name]: self._problem(name) for name in self.joints}
        self._health.publish(joints, problems, self._seconds())

    def _publish_states(self, stamp):
        """Every joint with a zero and a fresh reading. stamp: ns of the reading that came in."""
        msg = JointState()
        msg.header.stamp = Time(nanoseconds=stamp).to_msg()
        for name, joint in self.joints.items():
            if joint.zero.known and not self._problem(name):
                msg.name.append(self.names[name])
                msg.position.append(joint.angle)
                msg.velocity.append(joint.velocity)
        if msg.name:
            self._states.publish(msg)

    def stop(self):
        """Both axes to rest, once, as the process ends."""
        self._to_rest()

    def _to_rest(self):
        """Ask both axes for idle: the mechanical brakes hold the arm."""
        for name, joint in self.joints.items():
            idle = joint.axis.numbers.idle_state
            joint.lock()
            self.links.send(name, AxisCommand(requested_state=idle))

    # -- parameters -------------------------------------------------------------------
    def _apply(self, changed):
        """Use the live values as they are now, between two steps on the node's one thread."""
        settings = self.settings
        for name, joint in self.joints.items():
            joint.rules = settings.rules(name)
            joint.axis.gains.change(settings.gains(name))
        self.gate.timeout = settings.number("health_timeout")
        self.live.set_delay(settings.number("restart_delay"))
        periods = {
            "update_rate": (self._timer, 1.0 / settings.number("update_rate")),
            "health_period": (self._report, settings.number("health_period")),
        }
        for key in periods.keys() & changed.keys():
            timer, period = periods[key]
            timer.timer_period_ns = int(period * 1e9)
            timer.reset()
        for name in sorted(changed):
            self.get_logger().info(f"parameter {name} is now {changed[name]}")

    def _run_restart(self):
        self.get_logger().info("restart: parameters changed, both axes to rest and rebuilding")
        error = self._restart.run()
        if error:
            self.get_logger().error(f"restart failed, the old parts keep running: {error}")
        else:
            self.get_logger().info("restart: rebuilt, set the zeros again and send a zero command")

    def _rebuild(self):
        parts = self._make_parts()
        self.links.close()
        self._install(*parts)


def main():
    """ros2 run rover_joints arm_joints."""
    NodeProcess.run(ArmJointsNode, ArmJointsNode.stop, NodeProcess.events_executor)
