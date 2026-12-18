"""What the Topics screen reads, without Textual: the list with rates, the filter, the echo text,
and a sample set of topics that FakeHub and the tests use."""

import math
import time
from collections import deque
from dataclasses import dataclass

HISTORY = 30  # rate samples kept for the sparkline
WINDOW = 2.0  # s over which a rate is counted


@dataclass(frozen=True)
class TopicView:
    """One topic: its type, the rate now and the last rates.

    Example:
        TopicView("/cmd_vel", "geometry_msgs/msg/TwistStamped", 10.0, (9.0, 10.0))
    """

    name: str
    type: str
    hz: float = 0.0
    history: tuple = ()


class TopicRates:
    """Counts arrivals per topic. hear(name, at) on each message, rate(name, now) in Hz, and
    sample(now) once a second adds the rate to each topic's history.

    Example:
        rates = TopicRates()
        rates.hear("/a", 1.0)
        rates.rate("/a", 2.0)   # 0.5
    """

    def __init__(self):
        self._arrivals, self._history = {}, {}

    def hear(self, name, at):
        self._arrivals.setdefault(name, deque(maxlen=2000)).append(at)

    def rate(self, name, now) -> float:
        arrivals = self._arrivals.get(name)
        if not arrivals:
            return 0.0
        while arrivals and now - arrivals[0] > WINDOW:
            arrivals.popleft()
        return len(arrivals) / WINDOW

    def sample(self, now):
        for name in self._arrivals:
            self._history.setdefault(name, deque(maxlen=HISTORY)).append(self.rate(name, now))

    def history(self, name) -> tuple:
        return tuple(self._history.get(name, ()))

    def forget(self):
        self._arrivals.clear()
        self._history.clear()


class TopicFilter:
    """Topics whose name or type holds every word typed."""

    @staticmethod
    def apply(topics, words) -> list:
        wanted = words.lower().split()
        return [t for t in topics if all(w in f"{t.name} {t.type}".lower() for w in wanted)]


class TopicWords:
    """The words of the screen."""

    @staticmethod
    def hz(value) -> str:
        if value <= 0:
            return "0"
        return f"{value:.0f}" if value >= 10 else f"{value:.1f}"

    @staticmethod
    def yaml(value, depth=0, limit=60) -> str:
        """A message as YAML-like text: a dict or list of plain values, indented. A list of more
        than `limit` numbers is cut."""
        pad = "  " * depth
        if isinstance(value, dict):
            lines = []
            for key, item in value.items():
                if isinstance(item, dict | list | tuple) and item and not TopicWords._flat(item):
                    lines.append(f"{pad}{key}:")
                    lines.append(TopicWords.yaml(item, depth + 1, limit))
                elif TopicWords._flat(item) and item:
                    lines.append(f"{pad}{key}: {TopicWords.yaml(item, 0, limit)}")
                else:
                    lines.append(f"{pad}{key}: {TopicWords._plain(item)}")
            return "\n".join(lines)
        if isinstance(value, list | tuple):
            if all(not isinstance(v, dict | list | tuple) for v in value):
                cut = ", ".join(TopicWords._plain(v) for v in value[:limit])
                return f"{pad}[{cut}{', ...' if len(value) > limit else ''}]"
            return "\n".join(
                f"{pad}- " + TopicWords.yaml(v, depth + 1, limit).lstrip() for v in value[:limit]
            )
        return f"{pad}{TopicWords._plain(value)}"

    @staticmethod
    def _flat(value) -> bool:
        """A list of plain values: it goes on one line."""
        return isinstance(value, list | tuple) and all(
            not isinstance(v, dict | list | tuple) for v in value
        )

    @staticmethod
    def _plain(value) -> str:
        if isinstance(value, float):
            return f"{value:.6g}"
        if isinstance(value, bool):
            return "true" if value else "false"
        if isinstance(value, dict | list | tuple):
            return "[]" if not value else str(value)
        return "''" if value == "" else str(value)


class FakeTopics:
    """Sample topics that move by themselves. subscribed counts the subscribe calls that are
    open now: the tests check that it is 0 unless the Topics screen shows.

    Example:
        topics = FakeTopics(clock)
        topics.watch(True)
        topics.list()
    """

    SAMPLE = (
        ("/battery", "rover_msgs/msg/BatteryReadings", 10.0),
        ("/cmd_vel", "geometry_msgs/msg/TwistStamped", 20.0),
        ("/mobility/wheel_setpoints", "sensor_msgs/msg/JointState", 20.0),
        ("/can0/health", "rover_msgs/msg/CanHealth", 2.0),
        ("/can1/health", "rover_msgs/msg/CanHealth", 2.0),
        ("/safety/brake", "std_msgs/msg/Bool", 0.5),
        ("/mobility/steer_mode", "std_msgs/msg/String", 0.0),
    )

    def __init__(self, clock=time.monotonic):
        self._clock, self._began = clock, clock()
        self.subscribed = 0
        self.calls = []

    def watch(self, on):
        self.calls.append(("watch", on))
        self.subscribed = len(self.SAMPLE) if on else 0

    def list(self) -> tuple:
        t = self._clock() - self._began
        out = []
        for name, kind, rate in self.SAMPLE:
            hz = rate * (1 + 0.1 * math.sin(t + len(name))) if self.subscribed else 0.0
            history = tuple(
                rate * (1 + 0.1 * math.sin(t - a + len(name))) for a in range(HISTORY, 0, -1)
            )
            out.append(TopicView(name, kind, hz, history if self.subscribed else ()))
        return tuple(out)

    def message(self, name) -> str:
        self.calls.append(("message", name))
        if not self.subscribed:
            return ""
        t = self._clock() - self._began
        samples = {
            "/cmd_vel": {
                "header": {"stamp": {"sec": 1800000000, "nanosec": 0}, "frame_id": "base_link"},
                "twist": {
                    "linear": {"x": 0.4 * abs(math.sin(t)), "y": 0.0, "z": 0.0},
                    "angular": {"x": 0.0, "y": 0.0, "z": 0.1},
                },
            },
            "/battery": {"voltage": 24.6, "current": 6.0, "soc": 80.0},
            "/safety/brake": {"data": True},
        }
        return TopicWords.yaml(samples.get(name, {"data": f"sample of {name}"}))
