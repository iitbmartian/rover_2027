"""Pick each wheel's drive and steer joint out of the joint states, in the body convention."""

import math

MIN_DT = 0.01  # s between two outputs of one wheel, joint states arrive much faster


class EncoderSplitter:
    def __init__(self, stations, min_dt=MIN_DT):
        self.stations = stations  # {wheel: Station}
        self.min_dt = min_dt
        self.missing = set()  # joints that were asked for and not there
        self._joint_last = {}  # joint -> (position, stamp), to difference when there is no velocity
        self._wheel_last = {}  # wheel -> stamp of its last output

    def step(self, names, positions, velocities, stamp):
        """Return {wheel: ((drive, steer) position, (drive, steer) velocity)} for wheels due now.

        Positive drive rolls the rover forward, positive steer points the wheel left. stamp is the
        message time in seconds.
        """
        index = {name: i for i, name in enumerate(names)}
        out = {}
        for wheel, station in self.stations.items():
            last = self._wheel_last.get(wheel)
            # a time before the last one means the clock jumped back, which starts afresh
            if last is not None and 0.0 <= stamp - last < self.min_dt:
                continue
            drive = self._joint(station.drive_joint, index, positions, velocities, stamp)
            steer = self._joint(station.steer_joint, index, positions, velocities, stamp)
            if drive is None or steer is None:
                continue
            if not (math.isfinite(drive[1]) and math.isfinite(steer[0])):
                continue  # the speed and the angle are what is used
            signs = (station.drive_sign, station.steer_sign)
            out[wheel] = (
                (signs[0] * drive[0], signs[1] * steer[0]),
                (signs[0] * drive[1], signs[1] * steer[1]),
            )
            self._wheel_last[wheel] = stamp
        return out

    def _joint(self, joint, index, positions, velocities, stamp):
        """(position, velocity) of one joint, or None if the message does not carry it."""
        i = index.get(joint)
        if i is None:
            self.missing.add(joint)
            return None
        if i >= len(positions):
            return None
        position = positions[i]
        if i < len(velocities):
            velocity = velocities[i]
        else:
            before, then = self._joint_last.get(joint, (position, stamp))
            velocity = (position - before) / (stamp - then) if stamp > then else 0.0
        self._joint_last[joint] = (position, stamp)
        return position, velocity
