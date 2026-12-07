"""Heartbeat watching, bridge restart decisions, link quality. No rclpy, so tested without ROS."""

import math
from collections import OrderedDict, deque
from dataclasses import dataclass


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


OK, DEGRADED, POOR, LOST = range(4)  # the levels of rover_msgs/LinkStats


@dataclass
class LinkLimits:
    """Where the levels start. A probe counts as lost when no reply came within reply_timeout s."""

    rtt_degraded: float = 0.03  # s, 95th percentile round trip
    rtt_poor: float = 0.1  # s
    loss_degraded: float = 2.0  # %
    loss_poor: float = 10.0  # %
    reply_timeout: float = 1.0  # s
    lost_after: float = 2.0  # s without any reply
    recover_after: float = 10.0  # s at a better level before one step back up
    window: int = 50  # probes the percentile and the loss are taken over
    smoothing: float = 0.2  # weight of the newest round trip in the smoothed one


@dataclass
class LinkReport:
    rtt: float  # s, smoothed, -1 before the first reply
    rtt_p95: float  # s, -1 before the first reply
    loss_pct: float
    level: int


class LinkEstimator:
    """Round trip, loss and a level from probes sent and returned. Times in s on the rover clock.

    Before the first reply the level is LOST, and the first reply sets it to what is measured. After
    that it gets worse at once and better one step per recover_after s, so video does not flap.
    """

    def __init__(self, limits):
        self.limits = limits
        self.pending = OrderedDict()  # seq -> time sent, waiting for the reply
        self.replied = deque(maxlen=limits.window)  # True or False per settled probe
        self.rtts = deque(maxlen=limits.window)
        self.rtt = None
        self.last_reply = None
        self.level = LOST
        self.better_since = None
        self.judged = False  # the level has followed a reply at least once
        self.up_since = (
            None  # sent time of the first probe answered: older ones met a link not up yet
        )

    def sent(self, seq, now):
        self.pending[seq] = now

    def received(self, seq, sent, now):
        """The round trip in s, or None for a reply that is late, repeated or not ours.

        sent is the time the reply carries: one from before a restart of the prober has the same
        seq as a new probe but not the same time.
        """
        if seq not in self.pending or self.pending[seq] != sent:
            return None
        del self.pending[seq]
        if self.up_since is None:
            self.up_since = sent
        rtt = now - sent
        self.replied.append(True)
        self.rtts.append(rtt)
        a = self.limits.smoothing
        self.rtt = rtt if self.rtt is None else a * rtt + (1 - a) * self.rtt
        self.last_reply = now
        return rtt

    def _settle(self, now):
        while self.pending:
            seq, sent = next(iter(self.pending.items()))
            if now - sent < self.limits.reply_timeout:
                break
            del self.pending[seq]
            if self.up_since is not None and sent > self.up_since:
                self.replied.append(False)

    def p95(self):
        if not self.rtts:
            return None
        ordered = sorted(self.rtts)
        return ordered[math.ceil(0.95 * len(ordered)) - 1]

    def loss_pct(self):
        return 100.0 * self.replied.count(False) / len(self.replied) if self.replied else 0.0

    def measured(self, now):
        """The level the latest numbers point to, without hysteresis."""
        self._settle(now)
        lim = self.limits
        if self.last_reply is None or now - self.last_reply > lim.lost_after:
            return LOST
        p95, loss = self.p95(), self.loss_pct()
        if p95 > lim.rtt_poor or loss > lim.loss_poor:
            return POOR
        if p95 > lim.rtt_degraded or loss > lim.loss_degraded:
            return DEGRADED
        return OK

    def report(self, now):
        measured = self.measured(now)
        if measured >= self.level or not self.judged and self.rtt is not None:
            self.level, self.better_since = measured, None
            self.judged = self.rtt is not None
        elif self.better_since is None:
            self.better_since = now
        elif now - self.better_since >= self.limits.recover_after:
            self.level -= 1
            self.better_since = now
        p95 = self.p95()
        return LinkReport(
            rtt=-1.0 if self.rtt is None else self.rtt,
            rtt_p95=-1.0 if p95 is None else p95,
            loss_pct=self.loss_pct(),
            level=self.level,
        )
