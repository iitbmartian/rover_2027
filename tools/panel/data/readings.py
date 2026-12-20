"""The latest values the ROS thread hears, with the short histories of the graphs. No ROS."""

import math
import threading
from dataclasses import dataclass

from .series import Series
from .snapshot import BatteryView, BusView, CommandView, Trace, WheelView

WHEELS = ("fl", "fr", "bl", "br")


@dataclass(frozen=True)
class ReadingTimes:
    """Seconds.

    Example:
        ReadingTimes(wheel_span=10.0)
    """

    battery_span: float = 300.0  # the battery graph looks 5 minutes back
    battery_gap: float = 1.0
    wheel_span: float = 10.0  # each wheel's graph looks 10 seconds back
    wheel_gap: float = 0.1
    stale: float = 1.0  # without a message before a wheel counts as not heard
    bus_stale: float = 3.0
    battery_stale: float = 4.0


class WheelBook:
    """The readings and the targets of one wheel."""

    def __init__(self, name, times):
        self.name = name
        self.fresh_at = None
        self.valid = False
        names = ("angle", "angle_target", "speed", "speed_target")
        self.series = {n: Series(times.wheel_span, times.wheel_gap) for n in names}


class Readings:
    """Written by the ROS thread, read by the hub: one lock for both.

    angles are given in rad and speeds in rad/s of the wheel, the panel keeps degrees and m/s.

    Example:
        >>> readings = Readings(clock, wheel_radius=0.15)
        >>> readings.wheel("fl", 0.1, 2.0, valid=True)
        >>> readings.wheels()[0].speed
        0.3
    """

    def __init__(self, clock, wheel_radius=0.15, times=None, battery=None):
        """battery: a BatteryJudge; without one no voltage is low."""
        self._judge = battery
        self._clock, self._radius = clock, wheel_radius
        self._times = times or ReadingTimes()
        self._lock = threading.Lock()
        self._wheels = {w: WheelBook(w, self._times) for w in WHEELS}
        self._volts = Series(self._times.battery_span, self._times.battery_gap)
        self._amps = Series(self._times.battery_span, self._times.battery_gap)
        self._heard = None  # when the battery was last read
        self._buses = {}  # name -> (connected, state, time)
        self._command = (0.0, 0.0, 0.0)
        self._mode = ""
        self.changes = 0  # grows with every reading
        self._heard_at = None  # when the rover itself last said something

    def silence(self):
        """Seconds since the last message of the rover, None before the first. Commands count
        not: this laptop may have sent them."""
        return None if self._heard_at is None else self._clock() - self._heard_at

    def battery(self, volts, amps):
        now = self._clock()
        with self._lock:
            if not math.isfinite(volts):  # the box has no reading: the old voltage ages
                self._heard_at = now
                return
            self._volts.add(now, volts)
            self._amps.add(now, amps)
            self._heard = self._heard_at = now
            self.changes += 1

    def wheel(self, name, angle, speed, valid):
        now = self._clock()
        with self._lock:
            self._heard_at = now
            book = self._wheels.get(name)
            if book is None:
                return
            book.valid, book.fresh_at = valid, now
            if valid:
                book.series["angle"].add(now, math.degrees(angle))
                book.series["speed"].add(now, speed * self._radius)
            self.changes += 1

    def wheel_target(self, name, angle=None, speed=None):
        now = self._clock()
        with self._lock:
            book = self._wheels.get(name)
            if book is None:
                return
            if angle is not None:
                book.series["angle_target"].add(now, math.degrees(angle))
            if speed is not None:
                book.series["speed_target"].add(now, speed * self._radius)
            self.changes += 1

    def command(self, vx, vy, wz):
        with self._lock:
            self._command = (vx, vy, wz)
            self.changes += 1

    def mode(self, text):
        with self._lock:
            self._mode = text
            self.changes += 1

    def bus(self, name, connected, state):
        with self._lock:
            self._heard_at = self._clock()
            self._buses[name] = (connected, state, self._heard_at)
            self.changes += 1

    # -- what the snapshot takes ---------------------------------------------------------------
    def battery_view(self) -> BatteryView:
        now = self._clock()
        with self._lock:
            if self._heard is None or now - self._heard > self._times.battery_stale:
                return BatteryView(
                    volts_trace=self._trace(self._volts, now),
                    amps_trace=self._trace(self._amps, now),
                )
            volts = self._volts.last() or 0.0
            return BatteryView(
                True,
                volts,
                self._amps.last() or 0.0,
                self._judge.judge(volts) if self._judge else "ok",
                self._trace(self._volts, now),
                self._trace(self._amps, now),
            )

    def wheel_views(self) -> tuple:
        now = self._clock()
        with self._lock:
            return tuple(self._wheel_view(book, now) for book in self._wheels.values())

    def _wheel_view(self, book, now) -> WheelView:
        fresh = book.valid and book.fresh_at is not None
        fresh = fresh and now - book.fresh_at <= self._times.stale
        s = book.series
        return WheelView(
            book.name,
            fresh,
            s["angle"].last() if fresh else None,
            s["speed"].last() if fresh else None,
            s["angle_target"].last(),
            s["speed_target"].last(),
            self._trace(s["angle"], now),
            self._trace(s["angle_target"], now),
            self._trace(s["speed"], now),
            self._trace(s["speed_target"], now),
        )

    def bus_views(self, names) -> tuple:
        now = self._clock()
        with self._lock:
            views = []
            for name in names:
                heard = self._buses.get(name)
                if heard is None or now - heard[2] > self._times.bus_stale:
                    views.append(BusView(name, "unknown", "not heard"))
                else:
                    views.append(
                        BusView(name, "up" if heard[0] and heard[1] == "ok" else "down", heard[1])
                    )
            return tuple(views)

    def command_view(self, scale, source, modes, held) -> CommandView:
        with self._lock:
            vx, vy, wz = self._command
            return CommandView(self._mode, tuple(modes), scale, source, vx, vy, wz, tuple(held))

    @staticmethod
    def _trace(series, now) -> Trace:
        return Trace(series.ages(now), series.values())
