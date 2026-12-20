"""Plans the moves of arm_ik on a thread of its own. No ROS."""

import math
from concurrent.futures import ThreadPoolExecutor

from rover_arm_kinematics.model.arm_model import ArmModel, SolverRules
from rover_arm_kinematics.path.arm_planner import ArmPlanner, JointRange, ToolMove, Unreachable

from rover_arm_control.ik.ik_parameters import IkParameterTable


class ToolPlanner:
    """Holds the arm model and turns a goal of arm/move into a Trajectory.

    A plan takes many small steps of the solver, which may take longer than one period on the
    rover's computer. So the node asks for a plan, and looks for it at each of its steps. Only the
    planning thread touches the model while a plan is being made.

    Args:
        urdf: the path of the arm's URDF.
        value: value(name) gives a parameter of configs/arm/nodes/ik.yaml.

    Example:
        planner = ToolPlanner(urdf, value)
        planner.ask(goal, statuses)         # statuses: the JointStatus of shoulder and elbow
        planner.answer()                    # None, then (Trajectory, "") or (None, reason)
        planner.tool(statuses)              # (y, z) m, not while a plan is being made
    """

    def __init__(self, urdf, value):
        self._value = value
        self._model = ArmModel(urdf, float(value("wrist_pitch")), self._solver_rules())
        self._threads = ThreadPoolExecutor(max_workers=1, thread_name_prefix="arm_plan")
        self._plan = None

    def _solver_rules(self):
        value = self._value
        return SolverRules(
            tolerance=float(value("solver.tolerance")),
            iterations=int(value("solver.iterations")),
            straight_margin=float(value("solver.straight_margin")),
        )

    @property
    def busy(self):
        """True from ask until answer gave the plan."""
        return self._plan is not None

    def ask(self, goal, statuses):
        """Start to plan an ArmMove goal, with the parameters as they are now."""
        speed = min(abs(goal.speed) or float(self._value("tool.speed")), self._top_speed())
        move = ToolMove((goal.y, goal.z), speed, goal.straight)
        limits = JointRange(
            tuple(status.lower for status in statuses), tuple(status.upper for status in statuses)
        )
        self._model.rules = self._solver_rules()
        wrist = float(self._value("wrist_pitch"))
        rules = IkParameterTable.plan_rules(self._value)
        q = tuple(status.angle for status in statuses)
        self._plan = self._threads.submit(self._work, q, move, limits, rules, wrist)

    def _top_speed(self):
        return float(self._value("tool.top_speed"))

    def _work(self, q, move, limits, rules, wrist):
        if wrist != self._model.wrist_pitch:
            self._model.set_wrist_pitch(wrist)
        return ArmPlanner(self._model, rules).plan(q, move, limits)

    def answer(self):
        """(Trajectory, "") or (None, reason) once the plan is made, None before."""
        if self._plan is None or not self._plan.done():
            return None
        plan, self._plan = self._plan, None
        try:
            return plan.result(), ""
        except Unreachable as why:
            return None, str(why)

    def tool(self, statuses):
        """(y, z) m of the tool, NaN without the angles."""
        q = [status.angle for status in statuses]
        if self.busy or not all(map(math.isfinite, q)):
            return math.nan, math.nan
        return tuple(self._model.tool(q).tolist())

    def close(self):
        """End the thread."""
        self._threads.shutdown(wait=False, cancel_futures=True)
