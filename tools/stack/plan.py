"""What `rover up` will do, decided before anything starts: skip, start, or refuse.

The rule behind it is that no node ever runs twice: a level whose nodes all run is skipped, a
level that is partly up starts only its missing nodes, and a launch that would start a node that
already runs is refused.
"""

from dataclasses import dataclass, field

from app.output import UP, WAITING


class PlanError(Exception):
    """A level cannot start without a copy, or the start is refused for another reason."""

    def __init__(self, title, lines=(), fix=""):
        super().__init__(title)
        self.title, self.lines, self.fix = title, tuple(lines), fix


@dataclass(frozen=True)
class Skip:
    level: str
    note: str


@dataclass(frozen=True)
class Merged:
    """A level whose launch is one with an earlier level: it starts with it."""

    level: str
    into: str


@dataclass
class Launching:
    """One ros2 launch to start, for one level or for several that share the launch."""

    levels: list
    launch: object
    chosen: list = field(default_factory=list)  # the nodes the launch argument is asked for
    extra: list = field(default_factory=list)
    overrides: list = field(default_factory=list)  # name:=value that replace an argument only
    joined: list = field(default_factory=list)  # nodes of the levels that share the launch

    @property
    def owned(self) -> tuple:
        """The nodes to wait for."""
        return tuple(dict.fromkeys([*self.launch.nodes, *self.joined, *self.chosen]))

    def words(self, fields) -> list:
        """The words after `ros2 launch`."""
        value = ",".join(n.removesuffix(self.launch.suffix) for n in self.chosen)
        args = [a.format(**fields) for a in self.launch.with_argument(value)]
        for given in [*self.overrides, *self.extra]:
            key = given.split(":=", 1)[0] + ":="
            if any(a.startswith(key) for a in args):
                args = [given if a.startswith(key) else a for a in args]
            elif given in self.extra:
                args.append(given)
        return [self.launch.package, self.launch.file, *args]


@dataclass(frozen=True)
class Plan:
    steps: tuple  # Skip, Merged or the Launching of the level, in start order

    @property
    def launchings(self) -> list:
        return [s for s in self.steps if isinstance(s, Launching)]


class Planner:
    """Decides the steps for the levels in start order.

    alive(level) tells whether a launch of rover is still running for that level.
    """

    def __init__(self, levels, simulator, alive):
        self._levels = levels
        self._simulator = simulator
        self._alive = alive

    def plan(self, names, states, snapshot, extra=None) -> Plan:
        extra = extra or {}
        steps, pending = [], {}
        for name in names:
            if states[name].state in (UP, WAITING):
                steps.append(Skip(name, "already up, no copy started"))
                continue
            if self._alive(name):
                raise PlanError(
                    f"{name} was started and its nodes are not all up yet",
                    ["a second start would run its nodes twice"],
                    f"wait for it, or stop it: rover down {name}",
                )
            steps += self._level(name, snapshot, pending, extra.get(name, ()))
        overrides = list(extra.get("*", ()))
        for step in steps:
            if isinstance(step, Launching):
                step.overrides = overrides
        return Plan(tuple(steps))

    def _level(self, name, snapshot, pending, extra):
        found = []
        for launch in self._levels.get(name).launches_for(self._simulator):
            missing = [n for n in launch.nodes if not snapshot.has(n)]
            if not missing:
                continue
            if launch.key in pending:
                joined = pending[launch.key]
                self._join(joined, name, launch, missing, extra)
                found.append(Merged(name, joined.levels[0]))
                continue
            starting = self._launching(name, launch, missing, snapshot, extra)
            pending[launch.key] = starting
            found.append(starting)
        return found

    @staticmethod
    def _join(joined, name, launch, missing, extra):
        joined.levels.append(name)
        joined.joined += [n for n in launch.nodes if n not in joined.joined]
        chosen = [n for n in launch.selects if n in missing]
        joined.chosen = list(dict.fromkeys([*joined.chosen, *chosen]))
        joined.extra = list(dict.fromkeys([*joined.extra, *extra]))

    def _launching(self, name, launch, missing, snapshot, extra) -> Launching:
        running = [n for n in launch.always if snapshot.has(n)]
        if running:
            raise PlanError(
                f"{name}: {launch.file} also starts {', '.join(running)}, which already run",
                [
                    "that launch file cannot leave them out, so it would start a copy",
                    "this holds until the launch files are split, one for each level",
                ],
                "stop the level that owns them first, then start both levels in one command",
            )
        partly = len(missing) < len(launch.nodes)
        if launch.argument and any(a.startswith(f"{launch.argument}:=") for a in extra):
            raise PlanError(f"{launch.argument} is chosen by rover: leave it out")
        if not launch.argument:
            if partly:
                raise PlanError(
                    f"{name} is partly up: {', '.join(missing)} missing",
                    ["its launch file cannot start only the missing nodes"],
                    f"rover restart {name}",
                )
            return Launching([name], launch, [], list(extra))
        chosen = [n for n in launch.selects if n in missing]
        if not chosen:
            raise PlanError(
                f"{name}: {', '.join(missing)} cannot be started alone",
                ["no launch argument chooses them"],
                f"rover restart {name}",
            )
        return Launching([name], launch, chosen, list(extra))
