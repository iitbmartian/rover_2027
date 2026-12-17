"""What runs: the nodes of the ROS graph, and the state of each level against its node list."""

from dataclasses import dataclass

from app.output import DOWN, PARTLY, UP, WAITING


@dataclass(frozen=True)
class LevelState:
    """One level against the graph. state is UP, PARTLY, WAITING or DOWN."""

    name: str
    state: str
    running: tuple  # of its nodes
    missing: tuple
    waits_for: tuple = ()  # lower levels that are not up

    @property
    def detail(self) -> str:
        if self.state == PARTLY:
            return f"{', '.join(self.missing)} missing"
        if self.state == WAITING:
            return f"waits for {', '.join(self.waits_for)}"
        if self.state == UP:
            return f"{len(self.running)} of {len(self.running)}"
        return ""


class Snapshot:
    """The nodes found on the graph at one moment. Names compare without their namespace.

    Example:
        >>> Snapshot.parse("/zed/zed_node\\n/brake\\n").has("zed_node")
        True
    """

    def __init__(self, names=()):
        self._names = tuple(names)
        self._bare = {name.rsplit("/", 1)[-1] for name in self._names}

    @classmethod
    def parse(cls, text):
        """The names of `ros2 node list`: one per line, warnings and blank lines left out."""
        lines = (line.strip() for line in text.splitlines())
        return cls(line for line in lines if line.startswith("/"))

    def has(self, node) -> bool:
        return node in self._bare

    @property
    def duplicates(self) -> tuple:
        """Names that appear more than once: a node started twice."""
        seen = [name for name in self._names]
        return tuple(sorted({n for n in seen if seen.count(n) > 1}))


class Graph:
    """Reads the ROS graph through the shell of the rover command.

    Example:
        >>> Graph(context.ros, domain=10).snapshot().has("brake")
        False
    """

    def __init__(self, ros, domain):
        self._ros = ros
        self._domain = domain

    def snapshot(self) -> Snapshot:
        """Every node now. A graph that cannot be read is an empty one."""
        code, text = self._ros.output(["ros2", "node", "list"], self._domain)
        return Snapshot.parse(text) if code == 0 else Snapshot()


class Classifier:
    """The state of each level: up, partly up, waiting for a lower level, or down."""

    def __init__(self, levels, simulator=""):
        self._levels = levels
        self._simulator = simulator

    def all(self, snapshot) -> dict:
        """{level name: LevelState} for every level, lower levels first."""
        found = {}
        for name in self._levels.start_order(list(self._levels.names)):
            found[name] = self._one(name, snapshot, found)
        return found

    def _one(self, name, snapshot, found) -> LevelState:
        wanted = self._levels.get(name).nodes_for(self._simulator)
        running = tuple(n for n in wanted if snapshot.has(n))
        missing = tuple(n for n in wanted if n not in running)
        if not running:
            return LevelState(name, DOWN, (), missing)
        if missing:
            return LevelState(name, PARTLY, running, missing)
        below = tuple(
            n
            for n in self._levels.needs_of(name, self._simulator)
            if found.get(n) and found[n].state != UP
        )
        if below:
            return LevelState(name, WAITING, running, (), below)
        return LevelState(name, UP, running, ())
