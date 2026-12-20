"""From a tool position to a trajectory of the shoulder and the elbow. No ROS."""

import math
from dataclasses import dataclass

import numpy as np

from rover_arm_kinematics.path.trajectory import PathLimits, Trajectory

FIRST_BEND = math.radians(60.0)  # the elbow of the first guess, to each side of the stretched arm
SIDES = (1, -1)


class Unreachable(Exception):
    """The arm cannot make this move; the text says why."""


@dataclass(frozen=True)
class JointRange:
    """The angles the two joints may have, rad: (shoulder, elbow) each.

    Example:
        >>> JointRange((-1.5, -2.0), (1.5, 2.0)).holds((0.0, 2.01), margin=0.02)
        True
    """

    lower: tuple
    upper: tuple

    def holds(self, q, margin=1e-6):
        """True when every joint is inside, or at most `margin` rad outside."""
        pairs = zip(self.lower, q, self.upper, strict=True)
        return all(low - margin <= angle <= high + margin for low, angle, high in pairs)


@dataclass(frozen=True)
class PlanRules:
    """The speeds of a move and the steps of a straight line, from configs/arm/nodes/ik.yaml."""

    joint_speeds: tuple  # rad/s, (shoulder, elbow)
    joint_accelerations: tuple  # rad/s^2
    tool_acceleration: float  # m/s^2
    start_margin: float  # rad a joint may stand outside its limits when a move begins
    waypoint_spacing: float  # m between two solutions on a straight line
    largest_step: float  # rad a joint may turn between two of them


@dataclass(frozen=True)
class ToolMove:
    """Where the tool is to go and how."""

    target: tuple  # (y, z) m in base_link
    speed: float  # m/s of the tool
    straight: bool  # True: along a straight line


class ArmPlanner:
    """Plans a whole move and checks it, before anything moves.

    A joint that stands a little outside its limits may move back in. The elbow keeps its side when
    the target allows it.

    Example:
        planner = ArmPlanner(model, rules)
        trajectory = planner.plan((0.0, 0.3), ToolMove((0.5, 0.9), 0.05, False), joint_range)
    """

    def __init__(self, model, rules):
        self.model = model
        self.rules = rules

    def plan(self, q_now, move, limits):
        """The Trajectory from q_now to the target. Unreachable when there is none."""
        q_now = np.asarray(q_now, dtype=float)
        if not limits.holds(q_now, self.rules.start_margin):
            raise Unreachable("the arm stands outside its joint limits, check the zeros")
        goal = self.goal(q_now, move.target, limits)
        path = self._line(q_now, goal, limits) if move.straight else np.linspace(q_now, goal, 101)
        tools = np.array([self.model.tool(q) for q in path])
        steps = np.linalg.norm(np.diff(tools, axis=0), axis=1)
        rules = self.rules
        return Trajectory(
            path,
            PathLimits(
                (*rules.joint_speeds, move.speed),
                (*rules.joint_accelerations, rules.tool_acceleration),
            ),
            np.concatenate([[0.0], np.cumsum(steps)]),
        )

    def goal(self, q_now, target, limits):
        """The pose inside the limits with the tool at target, on the elbow's side of q_now if one
        is there, else the nearest."""
        near, far = self.model.reach
        distance = float(np.linalg.norm(np.asarray(target) - self.model.shoulder))
        if not near < distance < far:
            raise Unreachable(
                f"out of reach: {distance:.3f} m from the shoulder, the arm covers "
                f"{near:.3f} to {far:.3f} m"
            )
        found = []
        for side in SIDES:
            q = self.model.solve(target, self.model.toward(target, side * FIRST_BEND))
            if q is not None and limits.holds(q):
                changes_side = side == -self.model.side(q_now)
                found.append((changes_side, float(np.max(np.abs(q - q_now))), tuple(q)))
        if not found:
            raise Unreachable("outside the joint limits")
        return np.array(min(found)[2])

    def _line(self, q_now, goal, limits):
        """The poses along a straight line of the tool."""
        model, rules = self.model, self.rules
        start, end = model.tool(q_now), model.tool(goal)
        side = model.side(goal) or model.side(q_now) or 1
        if model.side(q_now) == -side:
            raise Unreachable("no straight line: the elbow has to bend the other way")
        count = max(20, math.ceil(np.linalg.norm(end - start) / rules.waypoint_spacing))
        path = [q_now]
        for k in range(1, count + 1):
            seed = path[-1].copy()
            if model.side(seed) != side:  # the stretched arm has no way to bend: give it one
                seed[1] = model.straight + side * model.rules.straight_margin
            q = model.solve(start + (end - start) * k / count, seed)
            if q is None or np.max(np.abs(q - path[-1])) > rules.largest_step:
                raise Unreachable("the straight line leaves the reach of the arm")
            if not limits.holds(q, 1e-6 if k == count else rules.start_margin):
                raise Unreachable("the straight line crosses a joint limit")
            path.append(q)
        return np.array(path)
