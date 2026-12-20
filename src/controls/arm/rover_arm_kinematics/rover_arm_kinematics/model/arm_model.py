"""The shoulder and the elbow of the arm's URDF, solved with placo. No ROS.

Both axes are parallel to x, so the two joints place the tool in the y-z plane of the arm's
base_link. The base and the wrist stand still: the base at 0, the wrist at wrist_pitch. The tool is
on the roll axis of the wrist, so a roll does not move it. A pose q is (shoulder, elbow) in rad, as
in the URDF.
"""

import math
from dataclasses import dataclass

import numpy as np

try:
    import placo
except ModuleNotFoundError as missing:
    raise ModuleNotFoundError(
        "the IK needs placo, which comes from pip: pip install placo==0.9.25"
    ) from missing

JOINTS = ("shoulder_pitch_joint", "elbow_pitch_joint")
WRIST_PITCH = "wrist_pitch_joint"
SHOULDER_LINK, ELBOW_LINK, TOOL = "upper_arm_link", "forearm_link", "tool_link"
STEP_LIMIT = 0.5  # rad, the largest step of one iteration
STRAIGHT_UP = math.pi / 2.0  # rad, the direction of the upper arm at shoulder 0


@dataclass(frozen=True)
class SolverRules:
    """When a solution counts, from configs/arm/nodes/ik.yaml."""

    tolerance: float  # m between the tool and its target
    iterations: int  # most steps of one solution
    straight_margin: float  # rad around the stretched arm where the elbow has no side


class ArmModel:
    """Tool positions and joint angles of the arm.

    Example:
        model = ArmModel(urdf_path, wrist_pitch=0.0, rules=SolverRules(1e-5, 60, 0.035))
        y, z = model.tool((0.2, 0.5))
        q = model.solve((y, z), seed=(0.0, 0.8))     # None when it finds nothing
        model.side(q)                                # 1 or -1, the way the elbow bends
    """

    def __init__(self, urdf_path, wrist_pitch, rules):
        self.rules = rules
        self._robot = placo.RobotWrapper(str(urdf_path), placo.Flags.ignore_collisions)
        self._solver = placo.KinematicsSolver(self._robot)
        self._solver.mask_fbase(True)
        for joint in self._robot.joint_names():
            if joint not in JOINTS:
                self._solver.mask_dof(joint)
        # Each solve is one Newton step. The position fixes both joints, so a limit inside the
        # solver has nothing to trade off: the planner checks the limits of the result.
        self._solver.dt = 1.0
        self._solver.enable_joint_limits(False)
        self._solver.enable_velocity_limits(True)
        for joint in JOINTS:
            self._robot.set_velocity_limit(joint, STEP_LIMIT)
        self._task = self._solver.add_position_task(TOOL, np.zeros(3))
        self._task.configure("tool", "soft", 1.0)
        self._task.mask.set_axises("yz")
        self.set_wrist_pitch(wrist_pitch)

    def set_wrist_pitch(self, pitch):
        """The wrist stands at `pitch` rad from now on."""
        self.wrist_pitch = float(pitch)
        self._robot.set_joint(WRIST_PITCH, self.wrist_pitch)
        self._place((0.0, 0.0))
        self.shoulder = self._at(SHOULDER_LINK)  # (y, z) m of its axis
        elbow, tool = self._at(ELBOW_LINK), self._at(TOOL)
        self.upper = float(np.linalg.norm(elbow - self.shoulder))  # m, shoulder to elbow
        self.fore = float(np.linalg.norm(tool - elbow))  # m, elbow to tool
        reach = tool - elbow
        # the elbow angle that puts the tool in line with the upper arm
        self.straight = self.wrap(STRAIGHT_UP - math.atan2(reach[1], reach[0]))

    @property
    def reach(self):
        """(nearest, farthest) m the tool can be from the shoulder axis."""
        return abs(self.upper - self.fore), self.upper + self.fore

    def tool(self, q):
        """(y, z) m of the tool in base_link."""
        self._place(q)
        return self._at(TOOL)

    def side(self, q):
        """The way the elbow bends, 1 or -1, and 0 while the arm is as good as stretched."""
        bend = self.wrap(q[1] - self.straight)
        return 0 if abs(bend) < self.rules.straight_margin else int(math.copysign(1, bend))

    def toward(self, target, bend):
        """The pose with the elbow bent by `bend` rad and the tool in the direction of target."""
        elbow = self.straight + bend
        now, wanted = self.tool((0.0, elbow)) - self.shoulder, np.asarray(target) - self.shoulder
        turn = math.atan2(wanted[1], wanted[0]) - math.atan2(now[1], now[0])
        return np.array([self.wrap(turn), self.wrap(elbow)])

    def solve(self, target, seed):
        """The pose near `seed` with the tool at target (y, z), None when none is found. It may lie
        outside the joint limits."""
        target = np.asarray(target, dtype=float)
        self._place(seed)
        self._task.target_world = np.array([0.0, *target])
        for _ in range(self.rules.iterations):
            self._solver.solve(True)
            self._robot.update_kinematics()
            if np.linalg.norm(self._at(TOOL) - target) < self.rules.tolerance:
                return np.array([self.wrap(self._robot.get_joint(j)) for j in JOINTS])
        return None

    @staticmethod
    def wrap(angle):
        """The same angle from -pi to pi."""
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def _place(self, q):
        for joint, angle in zip(JOINTS, q, strict=True):
            self._robot.set_joint(joint, float(angle))
        self._robot.update_kinematics()

    def _at(self, link):
        return np.array(self._robot.get_T_world_frame(link)[1:3, 3])
