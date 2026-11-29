"""Virtual constraint torques that hold the rocker suspension, no ROS.

Each constraint (a, b, ratio) asks for pos[a] - ratio * pos[b] to stay at its rest value, which is
captured once the rover has settled. A CAD nominal reference would push against the residual that
settling leaves behind and shove the rover along.
"""

# the order of the joints list of rocker_coupling_controller
JOINTS = ("FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint")


def load_constraints(coupling):
    """The coupling block of the geometry file -> a list of (joint_a, joint_b, ratio)."""
    four_bar = coupling["four_bar"]
    return [
        (four_bar["left"]["rear"], four_bar["left"]["front"], four_bar["left"]["ratio"]),
        (four_bar["right"]["rear"], four_bar["right"]["front"], four_bar["right"]["ratio"]),
        (coupling["differential"]["joints"][0], coupling["differential"]["joints"][1], -1.0),
    ]


class RockerCoupler:
    def __init__(self, constraints):
        self.constraints = constraints
        self.rest = None
        self.residuals = [0.0] * len(constraints)
        self.prev_torque = dict.fromkeys(JOINTS, 0.0)
        self.filtered = {}

    def capture(self, pos):
        self.rest = [pos[a] - r * pos[b] for a, b, r in self.constraints]

    def _velocities(self, vel, filter_tau, dt):
        # once per joint per step: a joint in two constraints must not be filtered twice
        if filter_tau <= 0.0:
            return vel
        alpha = dt / (filter_tau + dt)
        out = {}
        for name in JOINTS:
            previous = self.filtered.get(name, vel[name])
            out[name] = self.filtered[name] = previous + alpha * (vel[name] - previous)
        return out

    def step(self, pos, vel, dt, stiffness, damping, max_torque, max_torque_rate, filter_tau):
        """One control step. Returns the torques in the order of JOINTS."""
        vel = self._velocities(vel, filter_tau, dt)
        torque = dict.fromkeys(JOINTS, 0.0)
        for i, (a, b, ratio) in enumerate(self.constraints):
            error = (pos[a] - ratio * pos[b]) - self.rest[i]
            rate = vel[a] - ratio * vel[b]
            gain = stiffness * error + damping * rate
            self.residuals[i] = error
            torque[a] -= gain
            torque[b] += gain * ratio
        max_delta = max_torque_rate * dt
        for name in JOINTS:
            wanted = max(-max_torque, min(max_torque, torque[name]))
            delta = max(-max_delta, min(max_delta, wanted - self.prev_torque[name]))
            self.prev_torque[name] += delta
        return [self.prev_torque[name] for name in JOINTS]
