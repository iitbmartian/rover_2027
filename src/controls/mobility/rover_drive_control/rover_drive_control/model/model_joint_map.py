"""Drive stack joints and the suspension, under the names and signs of the robot model. No ROS."""

import math

from rover_node_kit.values.wheels import WHEELS


class ModelJointMap:
    """Keeps the latest value of every moving model joint.

    Joint names and signs of the wheels come from rover_kinematics.yaml (RoverGeometry). The
    suspension joints start at their rest angles until something reports them.

    Example:
        joints = ModelJointMap(geometry, {"FLS_joint": 0.0})
        joints.take_wheels({"fl_steer": 0.1}, {})
        names, positions, velocities = joints.state()
    """

    def __init__(self, geometry, suspension_rest):
        self._wheels = {}  # stack joint -> (model joint, sign)
        for wheel, station in zip(WHEELS, geometry.stations, strict=True):
            self._wheels[f"{wheel}_steer"] = (station.steer_joint, station.steer_sign)
            self._wheels[f"{wheel}_drive"] = (station.drive_joint, station.drive_sign)
        self._suspension = tuple(suspension_rest)
        self._position = {name: 0.0 for name, _ in self._wheels.values()}
        self._position.update(suspension_rest)
        self._velocity = dict.fromkeys(self._position, 0.0)

    def take_wheels(self, position, velocity):
        """Values by stack joint name; a missing or non-finite one keeps the last value."""
        for joint, (name, sign) in self._wheels.items():
            for source, target in ((position, self._position), (velocity, self._velocity)):
                if math.isfinite(source.get(joint, math.nan)):
                    target[name] = sign * source[joint]

    def take_suspension(self, position, velocity):
        """Values by model joint name; only the suspension joints given at start are taken."""
        for source, target in ((position, self._position), (velocity, self._velocity)):
            for name in self._suspension:
                if math.isfinite(source.get(name, math.nan)):
                    target[name] = source[name]

    def state(self):
        """(names, positions rad, velocities rad/s)."""
        names = list(self._position)
        return names, [self._position[n] for n in names], [self._velocity[n] for n in names]
