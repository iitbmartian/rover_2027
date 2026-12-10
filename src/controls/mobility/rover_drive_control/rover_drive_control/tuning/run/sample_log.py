"""Time stamped samples per joint, and the feedback jitter of a run."""

import numpy as np


class SampleLog:
    """u: the duty sent, y: the main measurement (wheel speed or steering angle), r: the steering
    rate. Times are seconds of the node clock.

    Example:
        log = SampleLog(["fl_drive"])
        log.add("fl_drive", "u", 0.01, 0.2)
        t, u = log.window("fl_drive", "u", 0.0, 1.0)
    """

    def __init__(self, joints):
        self.d = {j: {"u": [], "y": [], "r": []} for j in joints}
        self.arrivals = []  # (arrival s, stamp s) of stamped feedback

    def add(self, joint, key, t, value):
        self.d[joint][key].append((t, value))

    def last(self, joint, key, default=0.0):
        samples = self.d[joint][key]
        return samples[-1][1] if samples else default

    def window(self, joint, key, t0, t1):
        s = [(t, v) for t, v in self.d[joint][key] if t0 <= t <= t1]
        if not s:
            return np.array([]), np.array([])
        t, v = zip(*s, strict=True)
        return np.array(t), np.array(v)

    def jitter(self, windows):
        """p95 lateness (s) of stamped feedback inside the windows: arrival - stamp, less the
        smallest. 0 with fewer than 20 samples."""
        if not self.arrivals or not windows:
            return 0.0
        a = np.array(self.arrivals)
        late = a[:, 0] - a[:, 1]
        late = late - late.min()
        sel = np.zeros(len(a), dtype=bool)
        for t0, t1 in windows:
            sel |= (a[:, 0] >= t0) & (a[:, 0] <= t1)
        if sel.sum() < 20:
            return 0.0
        return float(np.percentile(late[sel], 95))
