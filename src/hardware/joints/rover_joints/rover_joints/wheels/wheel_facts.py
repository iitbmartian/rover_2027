"""What is known of each joint of a wheel now, in the terms of the joint health."""

from rover_drive_joints.health.joint_reasons import JointFacts

MAGNET_LOST = "magnet_lost"  # a status bit of the board's heartbeat


class WheelFacts:
    """Reads the track, the gate and the data age of one node into JointFacts. Holds no state.

    Example:
        facts = WheelFacts(tracks, gate, age, max_speed)
        facts.of("fl_steer", now)    # JointFacts; now in seconds
    """

    def __init__(self, tracks, gate, age, max_speed):
        self.tracks, self.gate, self.age, self.max_speed = tracks, gate, age, max_speed
        self.cuts = {}  # joint -> the words of the duty the node cuts into a pressed end stop

    def of(self, joint, now):
        """The facts of one joint, like "fl_steer", at `now` seconds on the node clock."""
        wheel, kind = joint.split("_")
        shared = {
            "heard": self.age.has_heard(wheel),
            "ready": self.gate.open(wheel, now),
            "fresh": not self.age.stale(wheel, now),
        }
        track = self.tracks[wheel]
        if kind == "drive":
            plausible = track.speed is None or abs(track.speed) <= self.max_speed
            return JointFacts(**shared, speed_ok=plausible, calibrated=track.drive_calibrated)
        return JointFacts(
            **shared,
            magnet=track.magnet_seen and MAGNET_LOST not in self.gate.flags(wheel),
            agree=not track.disagrees,
            speed_ok=abs(track.angle_rate) <= self.max_speed,
            gyro=track.rate_ok,
            calibrated=track.steer_calibrated,
            limit1=track.switches[0],
            limit2=track.switches[1],
            cut=self.cuts.get(joint, ""),
        )
