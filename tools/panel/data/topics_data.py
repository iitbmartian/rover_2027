"""What the Topics screen reads, without Textual: the list with rates, the filter, the echo text,
and a sample set of topics that FakeHub and the tests use."""

import math
import time
from collections import deque
from dataclasses import dataclass

HISTORY = 30  # rate samples kept for the sparkline
WINDOW = 2.0  # s over which a rate is counted
SLOW_WINDOW = 10.0  # s over which a topic slower than one message per WINDOW is counted
FIRST = 1.0  # s of messages before the first rate: a shorter count jumps about
SEARCH = 5.0  # s after the screen opens while the list is still growing
HEAVY = (  # only subscribed to while echoed: megabytes a second on the rover's Wi-Fi
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/msg/PointCloud2",
)


@dataclass(frozen=True)
class TopicView:
    """One topic: its type, the rate now and the last rates.

    Example:
        TopicView("/cmd_vel", "geometry_msgs/msg/TwistStamped", 10.0, (9.0, 10.0))
    """

    name: str
    type: str
    hz: float | None = 0.0  # None: not counted (an image that is not echoed)
    history: tuple = ()


class TopicRate:
    """The rate of one topic from its message count, None for its first FIRST seconds of messages
    (or WINDOW of silence). Under two messages in WINDOW it counts over SLOW_WINDOW, so a 0.5 Hz
    topic keeps its rate; silent for two periods, it reads 0.
    Example: TopicRate(now=0.0).read(now=1.0, count=20) gives 20.0
    """

    def __init__(self, now):
        self._marks = deque([(now, 0)])  # (time, count) of the last SLOW_WINDOW seconds
        self._heard = now  # when the count last grew
        self._began, self._first = now, None  # subscribed, and the mark before the first message

    def read(self, now, count) -> float | None:
        if count != self._marks[-1][1]:
            self._heard = now
            if self._first is None:  # the time before it is the subscription finding the topic
                self._marks, self._first = deque([self._marks[-1]]), self._marks[-1][0]
        self._marks.append((now, count))
        while len(self._marks) > 2 and now - self._marks[1][0] >= SLOW_WINDOW:
            self._marks.popleft()
        if self._first is None:
            return None if now - self._began < WINDOW else 0.0
        if now - self._first < FIRST:
            return None
        return self._hz(now)

    def _hz(self, now) -> float:
        messages, fast = self._since(now, WINDOW)
        if messages >= 2:
            return fast
        _, slow = self._since(now, SLOW_WINDOW)
        if slow > 0 and now - self._heard <= max(WINDOW, 2 / slow):
            return slow
        return fast

    def _since(self, now, seconds) -> tuple:
        """Messages and Hz from the newest mark at least `seconds` old, or the oldest, to now."""
        then, counted = next(
            (m for m in reversed(self._marks) if now - m[0] >= seconds), self._marks[0]
        )
        messages = self._marks[-1][1] - counted
        return messages, messages / (now - then) if now > then else 0.0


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
        if value is None:
            return "—"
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
        ("/health/power_box", "rover_msgs/msg/PowerBoxStatus", 1.0),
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
        self.searching = False
        self.calls = []

    def watch(self, on):
        self.calls.append(("watch", on))
        self.subscribed = len(self.SAMPLE) if on else 0
        self.searching = on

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
            "/health/power_box": {
                "battery_voltage": 24.6,
                "current": 6.0,
                "temperature": 31.0,
                "humidity": 45.0,
            },
            "/safety/brake": {"data": True},
        }
        return TopicWords.yaml(samples.get(name, {"data": f"sample of {name}"}))
