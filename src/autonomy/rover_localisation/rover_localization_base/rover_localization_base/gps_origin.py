"""The origin of the GPS odometry from several fixes. No ROS here.

navsat_transform_node takes its origin from one fix, whose noise then shifts every position it gives
for as long as it runs. So the first fixes are averaged into one, which is the first it gets. The
rover has to stand still while they are collected.
"""

import math


class OriginAverage:
    def __init__(self, count):
        if count < 1:
            raise ValueError(f"origin_fixes must be at least 1, got {count}")
        self.count = count
        self.fixes = []
        self.done = count == 1

    def add(self, latitude, longitude, altitude, usable=True):
        """None while collecting. Once, when the last fix is in: their mean (latitude, longitude,
        altitude). A fix that is not usable or not a number does not count."""
        if self.done or not usable or not all(map(math.isfinite, (latitude, longitude, altitude))):
            return None
        self.fixes.append((latitude, longitude, altitude))
        if len(self.fixes) < self.count:
            return None
        self.done = True
        first = self.fixes[0][1]
        # longitude as differences from the first, so that +-180 degrees does not average to 0
        east = sum((lon - first + 180.0) % 360.0 - 180.0 for _, lon, _ in self.fixes) / self.count
        return (
            sum(f[0] for f in self.fixes) / self.count,
            (first + east + 180.0) % 360.0 - 180.0,
            sum(f[2] for f in self.fixes) / self.count,
        )
