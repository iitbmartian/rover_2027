"""IK mode of the arm: arm/move takes the tool to a position, through arm/joint_targets.

Run with `ros2 launch rover_arm_control arm_nodes.launch.py`; every value is in
configs/arm/nodes/ik.yaml, the shape of the arm in the URDF of mrt_arm_description, and the joint
limits come from arm_joints with arm/joint_health. This node only plans and times: arm_joint_control
passes its targets on in ik mode, and arm_joints moves the joints and guards them.

Safe state: no targets. The joints then hold for a moment and go to their brakes.
"""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rover_msgs.action import ArmMove
from rover_msgs.msg import ArmJog
from rover_node_kit.node.live_parameters import LiveParameters
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_follower import BrakeFollower
from std_msgs.msg import String

from rover_arm_control.ik.ik_parameters import IkParameterTable
from rover_arm_control.ik.tool_planner import ToolPlanner
from rover_arm_control.joint.jog_intent import JogIntent
from rover_arm_control.motion.goal_slot import GoalSlot
from rover_arm_control.motion.joint_targets import JointTargets
from rover_arm_control.motion.joint_view import NAMES, JointView
from rover_arm_control.motion.motion_parameters import MotionParameters
from rover_arm_control.motion.motion_run import MotionRun
from rover_arm_control.settings import IK_FILE

IK_MODE = "ik"
URDF = Path("urdf") / "mrt_arm.urdf"  # of mrt_arm_description
STICK = "arm mode ik: the stick does not move the arm, arm/move does"
STICK_PERIOD = 5.0  # s, at most one warning this often


class ArmIkNode(Node):
    """Serves arm/move: plans a whole move, then plays it as joint targets.

    A goal is planned and checked before anything moves, and one that only asks (check_only) ends
    there. The brake, another arm mode, a joint that faults or is not heard, and a cancel end a
    move. After a failure the joints are told to stand still.

    Example:
        node = ArmIkNode(cli_args=PackageFiles().cli_args("arm_ik"))
    """

    def __init__(self, **node_kwargs):
        super().__init__("arm_ik", **node_kwargs)
        table = IkParameterTable.build()
        read = RequiredSettings(self, f"configs/{IK_FILE}").read
        values = {name: read(name) for name in table.rows}
        checked = {name: v for name, v in values.items() if name != "update_rate"}
        why = table.refusal(checked, {})
        if why:
            raise ValueError(f"parameter {why}")
        self.mode = None  # the arm mode in use, None before arm/mode arrives
        self.brake = False
        share = Path(get_package_share_directory("mrt_arm_description"))
        self._planner = ToolPlanner(share / URDF, self._value)
        self._view = JointView(self)
        self._targets = JointTargets(self, "joint_targets")
        self._request = None  # the goal that runs
        self._run = None  # its MotionRun, None while it is planned
        self._duration = 0.0  # s of its plan
        self._warned = -math.inf
        self.create_subscription(String, "mode_in_use", self.on_mode, LATCHED)
        self.create_subscription(ArmJog, "jog", self.on_jog, 10)
        BrakeFollower(self, self.on_brake)
        self._goal = GoalSlot(self, ArmMove, "arm/move", self.on_goal)
        self.create_timer(1.0 / float(values["update_rate"]), self.step)
        self.live = LiveParameters(self, table, self._log_changes, None, delay=0.0)
        self.get_logger().info("arm IK up, waiting for arm/move")

    def _value(self, name):
        return self.get_parameter(name).value

    def _log_changes(self, changed):
        for name in sorted(changed):
            self.get_logger().info(f"parameter {name} is now {changed[name]}, from the next move")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _statuses(self):
        """The JointStatus of the shoulder and of the elbow."""
        timeout = float(self._value("state_timeout"))
        return {joint: self._view.status(joint, timeout) for joint in NAMES}

    # -- input --------------------------------------------------------------------------
    def on_mode(self, msg):
        """Follow the arm mode; leaving ik ends a move."""
        self.mode = msg.data
        self._stop_if_not_allowed()

    def on_brake(self, engaged):
        """Follow the brake; engaging it ends a move."""
        self.brake = engaged
        self._stop_if_not_allowed()

    def on_jog(self, msg):
        """Tell an operator who moves the stick in ik mode that it does nothing."""
        if self.mode != IK_MODE or not JogIntent.of(msg).deflected:
            return
        if self._now() - self._warned >= STICK_PERIOD:
            self._warned = self._now()
            self.warn(STICK)

    def warn(self, text):
        """Log a warning."""
        self.get_logger().warn(text)

    def on_goal(self, request):
        """A goal of arm/move: ask for its plan, or answer why not."""
        statuses = self._statuses()
        why = self._not_allowed(request) or self._goal_problem(request, statuses)
        if why:
            self._finish(False, why)
            return
        self._request, self._duration = request, 0.0
        self._planner.ask(request, list(statuses.values()))

    def _not_allowed(self, request):
        """Why the arm may not move now, empty when it may. Only asking is always allowed."""
        if request is None or request.check_only:
            return ""
        if self.brake:
            return "the brake is engaged"
        return "" if self.mode == IK_MODE else f"the arm mode is {self.mode}, not {IK_MODE}"

    def _goal_problem(self, request, statuses):
        if self._planner.busy:
            return "still planning the last goal"
        if not all(map(math.isfinite, (request.y, request.z, request.speed))):
            return "the goal is not a number"
        for joint, status in statuses.items():
            if not math.isfinite(status.angle):
                return f"the {joint} has no angle: {status.reason or 'nothing heard'}"
            if not math.isfinite(status.lower + status.upper):
                return f"no limits of the {joint} from arm_joints"
        return ""

    def _stop_if_not_allowed(self):
        why = self._not_allowed(self._request)
        if why:
            self._finish(False, why)

    # -- the move -------------------------------------------------------------------------
    def step(self):
        """One period of a goal: wait for the plan, then follow it."""
        plan = self._planner.answer()  # taken also when its goal has ended meanwhile
        if self._request is None:
            return
        if self._run is None:
            if self._goal.cancelled:
                self._finish(False, "cancelled")
            elif plan is not None:
                self._take(*plan)
            return
        if self._goal.cancelled:
            self._run.stop()
        statuses = self._statuses()
        self._targets.send(self._run.step(statuses, self._now()))
        y, z = self._planner.tool(list(statuses.values()))
        self._goal.feedback(remaining=float(self._run.remaining), y=y, z=z)
        if self._run.outcome is not None:
            self._finish(self._run.outcome.success, self._run.outcome.message)

    def _take(self, trajectory, why):
        """Start the planned move, or answer a goal that has no plan or only asked."""
        if trajectory is None:
            self._finish(False, why)
            return
        self._duration = trajectory.duration
        if self._request.check_only:
            self._finish(True, "the tool can get there")
            return
        goal = self._request
        self.get_logger().info(f"moving to y {goal.y:.3f} z {goal.z:.3f}, {self._duration:.1f} s")
        times = MotionParameters.times(self._value)
        self._run = MotionRun(tuple(NAMES), trajectory, times)

    def _finish(self, success, message):
        """Answer the goal. A tool that has arrived is held, else the joints are told to stand
        still."""
        if self._run is not None and not success:
            self._targets.send({})
        self._request = self._run = None
        duration, self._duration = self._duration, 0.0
        self._goal.finish(success, message, duration=duration)
        self.get_logger().info(f"arm/move: {message}")

    def stop(self):
        """The joints stand still, as the process ends."""
        if self._run is not None:
            self._targets.send({})
        self._planner.close()

    def destroy_node(self):
        """Close the action with the node."""
        self._goal.close()
        super().destroy_node()


def main():
    """ros2 run rover_arm_control arm_ik."""
    NodeProcess.run(ArmIkNode, on_exit=ArmIkNode.stop)
