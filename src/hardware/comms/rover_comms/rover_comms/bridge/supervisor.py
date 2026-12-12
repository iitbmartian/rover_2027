"""Decide when to restart the bridge, and do it. No rclpy."""

import subprocess


class Supervisor:
    """Decide when to restart a bridge that runs but no longer forwards (zenoh-plugin-ros2dds #764).

    Restart when the heartbeat has been silent for silent_after s and the peer still answers a
    ping, so the radio is up but the bridge is stuck. Not more often than every cooldown s.
    """

    def __init__(self, silent_after, cooldown, now):
        self.silent_after = silent_after
        self.cooldown = cooldown
        self.last_restart = now - cooldown

    def due(self, silence_age, now):
        """True when it is worth asking whether the peer answers."""
        return silence_age >= self.silent_after and now - self.last_restart >= self.cooldown

    def restarted(self, now):
        self.last_restart = now


class Commands:
    """The two programs the supervisor runs."""

    @staticmethod
    def succeeds(command, timeout):
        try:
            return subprocess.run(command, capture_output=True, timeout=timeout).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def ping(self, host):
        """True when the host answers one ping."""
        return self.succeeds(["ping", "-c", "1", "-W", "1", host], timeout=3)

    def restart(self, command):
        return self.succeeds(command, timeout=30)
