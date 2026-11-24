"""Torque helpers that stand in for the suspension's closed kinematic loops. No ROS import.

URDF cannot express the loops, so each constraint a - ratio * b = rest becomes a stiff virtual
spring and damper between two rocker joints: equal and opposite torques, so no net work is done.

    e   = (a - ratio * b) - rest      the residual, zero when the constraint holds
    g   = stiffness * e + damping * edot
    tau_a -= g,  tau_b += g * ratio

RockerHolder is the single-joint case, used when the other three rockers are held by the physics
engine and only the leader needs a spring. Both limit the torque and how fast it may change, and
both ignore a joint sample that is not a finite number, because a NaN clamped with min and max
becomes the full torque limit.
"""

import math

from rover_gazebo.limits import FirstOrderFilter, clamp, ramp


class RockerCoupler:
    """Four rockers, three constraints. Joint torques are returned in a dict keyed by joint name."""

    def __init__(
        self,
        order,
        constraints,
        rest,
        stiffness,
        damping,
        max_torque,
        max_torque_rate,
        filter_tau,
        dt,
    ):
        self.order = list(order)
        self.constraints = [tuple(c) for c in constraints]  # (joint_a, joint_b, ratio)
        self.rest = list(rest)
        self.stiffness = stiffness
        self.damping = damping
        self.max_torque = max_torque
        self.max_torque_rate = max_torque_rate
        self.dt = dt
        self.filters = {j: FirstOrderFilter(filter_tau) for j in self.order}
        self.prev_tau = dict.fromkeys(self.order, 0.0)
        self.residuals = [0.0] * len(self.constraints)
        self._pos = dict.fromkeys(self.order, 0.0)  # last good samples
        self._vel = dict.fromkeys(self.order, 0.0)

    def residuals_at(self, pos):
        """The residuals for a pose, used to capture the rest pose once the rover has settled."""
        return [pos[a] - ratio * pos[b] for a, b, ratio in self.constraints]

    def step(self, pos, vel):
        for j in self.order:
            if math.isfinite(pos.get(j, math.nan)) and math.isfinite(vel.get(j, math.nan)):
                self._pos[j], self._vel[j] = pos[j], vel[j]
        # Filtered once per joint per cycle. Three joints sit in two constraints, and filtering
        # inside the constraint loop would run their one-pole filter at double rate.
        filtered = {j: self.filters[j].update(self._vel[j], self.dt) for j in self.order}

        tau = dict.fromkeys(self.order, 0.0)
        for i, (a, b, ratio) in enumerate(self.constraints):
            e = (self._pos[a] - ratio * self._pos[b]) - self.rest[i]
            edot = filtered[a] - ratio * filtered[b]
            g = self.stiffness * e + self.damping * edot
            self.residuals[i] = e
            tau[a] -= g
            tau[b] += g * ratio

        max_delta = self.max_torque_rate * self.dt
        for j in self.order:
            wanted = clamp(tau[j], self.max_torque)
            self.prev_tau[j] = ramp(self.prev_tau[j], wanted, max_delta)
        return dict(self.prev_tau)


class RockerHolder:
    """One rocker joint held near its rest pose by a spring and damper."""

    def __init__(self, rest, stiffness, damping, max_torque, max_torque_rate, filter_tau, dt):
        self.rest = rest
        self.stiffness = stiffness
        self.damping = damping
        self.max_torque = max_torque
        self.max_torque_rate = max_torque_rate
        self.dt = dt
        self.filter = FirstOrderFilter(filter_tau)
        self.prev_tau = 0.0
        self.residual = 0.0
        self._pos = 0.0
        self._vel = 0.0

    def step(self, pos, vel):
        """Hold against the rest pose."""
        return self._hold(pos, vel, self.rest)

    def pre_capture_step(self, pos, vel):
        """The same hold toward zero, while the rest pose is still being waited for."""
        return self._hold(pos, vel, 0.0)

    def _hold(self, pos, vel, target):
        if math.isfinite(pos) and math.isfinite(vel):
            self._pos, self._vel = pos, vel
        velocity = self.filter.update(self._vel, self.dt)
        e = self._pos - target
        self.residual = e
        wanted = clamp(-(self.stiffness * e + self.damping * velocity), self.max_torque)
        self.prev_tau = ramp(self.prev_tau, wanted, self.max_torque_rate * self.dt)
        return self.prev_tau
