"""Link heartbeat watching and bridge restart decisions. No rclpy, so tested without ROS."""


class Silence:
    """Time since the last heartbeat. Before the first one, counted from the start."""

    def __init__(self, now):
        self.last = now

    def heard(self, now):
        self.last = now

    def age(self, now):
        return now - self.last


class Supervisor:
    """Decide when to restart a bridge that runs but no longer forwards (zenoh-plugin-ros2dds #764).

    Restart when the heartbeat has been silent for silent_after s and the peer still answers a
    ping, so the radio is up but the bridge is stuck. Not more often than every cooldown s.
    """

    def __init__(self, silent_after, cooldown, now):
        self.silent_after = silent_after
        self.cooldown = cooldown
        self.last_restart = now - cooldown

    def should_restart(self, silence_age, peer_answers, now):
        if silence_age < self.silent_after or now - self.last_restart < self.cooldown:
            return False
        return bool(peer_answers)

    def restarted(self, now):
        self.last_restart = now
