"""Unity in lockstep, without ROS: Unity publishes a state and waits, this decides the answer.

For every state: the state goes through the link emulator, the samples that have arrived are
handed out, and once the controller has answered each of them the reply says "from the state at t,
apply this effort for duration s, then report again". All times are Unity's physics time. A
controller that stops answering is stepped past after a wall time, and after three misses it is no
longer waited for.
"""

import math

# a state this close to the last one is the same state sent again, s
SAME = 1e-9
# misses in a row after which the controller is not waited for
MISSES = 3


class Lockstep:
    """Which answer Unity gets for each state, and when. All times are Unity's physics time (s).

    machine = Lockstep(link, effort_timeout=0.25, physics_dt=0.005, max_step=0.01,
                       reply_timeout=0.2)
    samples, reply = machine.on_state(t, pos, vel, angle, time.monotonic())
    """

    def __init__(self, link, effort_timeout, physics_dt, max_step, reply_timeout):
        self.link = link  # a LinkEmulator
        self.effort_timeout = float(effort_timeout)
        self.physics_dt, self.max_step = float(physics_dt), float(max_step)
        self.reply_timeout = float(reply_timeout)  # wall s
        self.t = None  # stamp of the state being answered
        self.pending = 0  # controller answers still expected for it
        self.reply = None  # (t, duration, effort) last sent
        self.wait_start = 0.0
        self.last_command = -math.inf
        self.waits, self.misses = True, 0  # whether the controller is waited for
        self.sent = []  # recent sample stamps, to recognise answers
        self.timeouts = 0

    def on_state(self, t, pos, vel, angle, wall):
        """A state of Unity. Returns (samples that arrived, reply to send now or None)."""
        if self.t is not None and t <= self.t + SAME:
            again = self.reply is not None and abs(t - self.reply[0]) < SAME
            return [], self.reply if again else None  # Unity got no answer and sent it again
        self.pending = 0  # a newer state: Unity did not wait for the older answer
        self.t = t
        self.link.on_state(t, pos, vel, angle)
        samples = self.link.due_feedback(t)
        if samples:
            self.sent = (self.sent + [t])[-20:]
            if self.waits:
                self.pending, self.wait_start = len(samples), wall
                return samples, None
        return samples, self._reply()

    def on_command(self, stamp, effort):
        """The controller's effort, stamped like the sample it answers. Returns a reply or None."""
        if self.t is None:
            return None
        self.link.on_command(self.t, effort)
        self.last_command = self.t
        if any(abs(stamp - x) < SAME for x in self.sent):
            self.waits, self.misses = True, 0
        if self.pending and abs(stamp - self.t) < SAME:
            self.pending -= 1
            if self.pending == 0:
                return self._reply()
        return None

    def check(self, wall):
        """Step on without a controller that does not answer. Returns a reply or None."""
        if not self.pending or wall - self.wait_start <= self.reply_timeout:
            return None
        self.pending = 0
        self.misses += 1
        self.timeouts += 1
        self.waits = self.misses < MISSES
        return self._reply()

    def _reply(self):
        effort = self.link.applied(self.t)
        if self.t - self.last_command > self.effort_timeout:  # watchdog, on Unity's clock
            effort = dict.fromkeys(effort, 0.0)
        later = self.link.next_event(self.t)
        duration = min(self.max_step, later - self.t) if math.isfinite(later) else self.max_step
        self.reply = (self.t, max(duration, self.physics_dt), effort)
        return self.reply
