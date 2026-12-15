"""The steering cut-off: a wheel past its range that keeps turning out is stopped. No ROS.

A wheel is cut when its angle is past steer_limit plus a margin and it then turns further out by
more than OUTWARD from the innermost angle it has reached there. That catches a loop that pushes
the wrong way (a reversed motor or sensor sign), which a limit on the setpoint alone cannot: such a
loop believes it pushes the wheel back in. A distance, not a rate: the measured angle jitters by
about 0.4 deg, which as a rate over one 10 ms step looks like a fast turn. A cut wheel stays cut
until reset, which the node calls when the brake is engaged, and at no other time: a short loss of
feedback restarts the loops but must not let a cut wheel run out again.
"""

import math


class SteerOverrun:
    """Which steering joints are cut, and the judgement of each step.

    Example:
        overrun = SteerOverrun(2.09)
        overrun.judge("fl_steer", 2.2)  # False: past the bound, the innermost angle there so far
        overrun.judge("fl_steer", 2.3)  # True: 0.1 rad further out
    """

    OUTWARD = math.radians(2.0)  # rad further out than the innermost angle past the bound

    def __init__(self, bound):
        self.bound = bound  # rad, steer_limit plus the margin
        self.cut = set()
        self._innermost = {}  # joint: smallest |angle| seen since it went past the bound

    def reset(self):
        self.cut.clear()
        self._innermost.clear()

    def judge(self, joint, position):
        """True when the joint is cut."""
        if joint in self.cut:
            return True
        out = abs(position)
        if not out > self.bound:
            self._innermost.pop(joint, None)
            return False
        innermost = min(self._innermost.get(joint, out), out)
        self._innermost[joint] = innermost
        if out - innermost > self.OUTWARD:
            self.cut.add(joint)
            return True
        return False
