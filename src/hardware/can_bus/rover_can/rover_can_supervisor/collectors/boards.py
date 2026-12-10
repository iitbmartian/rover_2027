"""What the frames of each board say: rates against its class file, replies, last decoded values."""

from collections import deque
from dataclasses import dataclass

from rover_can_supervisor.status.readings import worst

JUDGED_STATES = ("healthy", "unhealthy", "unknown")  # a lost or stopped board has no rate to judge


@dataclass(frozen=True)
class BoardPlan:
    """One board to watch: its class (frames, settings) and the config_hash its launch gives it.

    Example:
        >>> BoardPlan("fr", 1, can_class, expected_hash=0x1234).name  # doctest: +SKIP
        'fr'
    """

    name: str
    node_id: int
    can_class: object  # rover_configs CanClass
    expected_hash: object  # int, or None where the launch gives the board none


@dataclass(frozen=True)
class BoardOptions:
    """Settings of the BoardCollector, from config/can_supervisor.yaml.

    Example:
        >>> options = BoardOptions(
        ...     rate_window=2.0, rate_fraction=0.8, latency_warn=0.05, restart_window=30.0)
        >>> options.rate_window
        2.0
    """

    rate_window: float  # s over which rates are measured
    rate_fraction: float  # a rate below this share of the expected one is a warning
    latency_warn: float  # s from heartbeat request to reply
    restart_window: float  # s a restart counts as recent


class _Seen:
    """What one board's frames showed so far."""

    def __init__(self):
        self.times = {}  # frame name -> deque of arrival times
        self.first = {}  # frame name -> first arrival
        self.last = {}  # frame name -> {field: value}
        self.ranges = {}  # (frame, field) -> [min, max]
        self.reply = {}  # decoded heartbeat reply
        self.restarts = deque()  # times a restart began
        self.restarted = False
        self.sent_sequence = None


class BoardCollector:
    """Decodes the frames of the boards with the layouts of configs/can/classes and judges them.

    take() is called for every frame on can/<board>/rx and tx, detail() once per status cycle. The
    detail is (level, text, values). It warns of a rate below its fraction of the class's period, a
    slow heartbeat reply, or a config_hash that is not the launch's. The values are the rates, the
    reply fields, the sequence lag and every decoded field with its minimum and maximum since start.

    Example:
        collector = BoardCollector([BoardPlan("fr", 1, can_class, 0x1234)], options)
        collector.take("fr", "rx", 4, data, now)
        level, text, values = collector.detail("fr", "healthy", 0.002, now)
    """

    def __init__(self, plans, options):
        self._plans = {p.name: p for p in plans}
        self._options = options
        self._seen = {p.name: _Seen() for p in plans}

    def take(self, board, direction, frame_type, data, now):
        """A frame of `direction` (rx or tx) and `frame_type` arrived at time `now`."""
        plan = self._plans.get(board)
        layout = self._layout(plan, direction, frame_type)
        if layout is None or len(data) != layout.length:
            return
        seen = self._seen[board]
        if direction == "tx":
            self._take_sent(seen, layout, data)
            return
        values = layout.decode(bytes(data))
        seen.times.setdefault(layout.name, deque()).append(now)
        seen.first.setdefault(layout.name, now)
        seen.last[layout.name] = values
        for name, value in values.items():
            if value is not None:
                low, high = seen.ranges.setdefault((layout.name, name), [value, value])
                seen.ranges[(layout.name, name)] = [min(low, value), max(high, value)]
        if layout.name == plan.can_class.heartbeat:
            self._take_reply(seen, plan, values, now)

    def restarts_recent(self, board, now):
        """How many restarts the board reported in the last restart_window seconds."""
        seen = self._seen.get(board)
        if not seen:
            return 0
        while seen.restarts and now - seen.restarts[0] > self._options.restart_window:
            seen.restarts.popleft()
        return len(seen.restarts)

    def detail(self, board, state, heartbeat_delay, now):
        """(level, text, values) of one board; ('ok', '', {}) if never heard or not planned."""
        plan, seen = self._plans.get(board), self._seen.get(board)
        if not seen or not (seen.last or seen.sent_sequence is not None):
            return "ok", "", {}
        findings, values = [], {}
        self._rates(plan, seen, state, now, findings, values)
        self._latency(heartbeat_delay, findings, values)
        self._reply(plan, seen, findings, values)
        values["restarts"] = str(self.restarts_recent(board, now))
        for (frame, name), (low, high) in seen.ranges.items():
            if frame == plan.can_class.heartbeat:
                continue  # its fields are shown by _reply
            last = seen.last[frame][name]
            if last is not None:
                unit = plan.can_class.frame(frame).field(name).unit
                values[f"{frame}.{name}"] = f"{last:.4g} {unit} (min {low:.4g}, max {high:.4g})"
        return (
            worst(level for level, _ in findings),
            "; ".join(text for _, text in findings),
            values,
        )

    @staticmethod
    def _layout(plan, direction, frame_type):
        if plan is None:
            return None
        for frame in plan.can_class.frames_to(direction):
            if frame.type == frame_type:
                return frame
        return None

    @staticmethod
    def _take_sent(seen, layout, data):
        if any(f.name == "sequence" for f in layout.fields):
            seen.sent_sequence = layout.decode(bytes(data))["sequence"]

    def _take_reply(self, seen, plan, values, now):
        seen.reply = values
        bit = plan.can_class.settings.get("state_bits", {}).get("restarted")
        state = values.get("state")
        if bit is None or state is None:
            return
        restarted = bool(int(state) >> bit & 1)
        if restarted and not seen.restarted:
            seen.restarts.append(now)
        seen.restarted = restarted

    def _rates(self, plan, seen, state, now, findings, values):
        window = self._options.rate_window
        for frame in plan.can_class.frames_to("rx"):
            times = seen.times.get(frame.name)
            if not (frame.period and times) or now - seen.first[frame.name] < window:
                continue
            while times and times[0] < now - window:
                times.popleft()
            measured, expected = len(times) / window, 1.0 / frame.period
            values[f"{frame.name}.rate"] = f"{measured:.1f} Hz of {expected:g} Hz"
            if state in JUDGED_STATES and measured < self._options.rate_fraction * expected:
                findings.append(("warn", f"{frame.name} {measured:.0f} of {expected:.0f} Hz"))

    def _latency(self, delay, findings, values):
        if delay < 0:
            return
        values["heartbeat_latency_ms"] = f"{delay * 1000:.1f}"
        if delay > self._options.latency_warn:
            findings.append(("warn", f"heartbeat reply took {delay * 1000:.0f} ms"))

    def _reply(self, plan, seen, findings, values):
        reply = seen.reply
        if not reply:
            return
        for name in ("last_sequence", "overflows", "protocol_version"):
            if reply.get(name) is not None:
                values[f"{plan.can_class.heartbeat}.{name}"] = f"{reply[name]:.0f}"
        key = f"{plan.can_class.heartbeat}.config_hash"
        got = reply.get("config_hash")
        if got is not None:
            got = int(got)
            if plan.expected_hash is None:
                values[key] = f"0x{got:04x}"
            elif got == plan.expected_hash:
                values[key] = f"0x{got:04x} (the launch has the same)"
            else:
                values[key] = f"0x{got:04x} (differs from the launch's 0x{plan.expected_hash:04x})"
                findings.append(
                    (
                        "warn",
                        f"config_hash 0x{got:04x}, the launch has 0x{plan.expected_hash:04x}: "
                        "restart the node or reflash the board",
                    )
                )
        if seen.sent_sequence is not None and reply.get("last_sequence") is not None:
            lag = (int(seen.sent_sequence) - int(reply["last_sequence"])) % 256
            values["sequence_lag"] = str(lag)


class BoardPlans:
    """The BoardPlan of every board of configs/can/nodes.yaml. Holds no state.

    Example:
        plans = BoardPlans.of(config, hashes={"fr": 0x1234})
    """

    @staticmethod
    def of(config, hashes, boards=None):
        """Plans for `boards` (default: all). hashes: {board: config_hash} that the launch gives;
        a negative one is not checked, as wheel_sensor does not check it."""
        return [
            BoardPlan(
                n.name,
                n.node_id,
                config.can_class(n.class_name),
                BoardPlans._checked(hashes.get(n.name)),
            )
            for n in config.nodes
            if boards is None or n.name in boards
        ]

    @staticmethod
    def _checked(value):
        return value if value is not None and value >= 0 else None
