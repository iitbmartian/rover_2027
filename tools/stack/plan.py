"""What `rover up` will do, decided before anything starts: skip, start, or refuse.

The rule behind it is that no node ever runs twice: a process whose nodes all run is skipped, a
process that is partly up starts only its missing nodes, and a launch that would start a node that
already runs is refused.
"""

from dataclasses import dataclass, field

from app.output import UP, WAITING


class PlanError(Exception):
    """A process cannot start without a copy, or the start is refused for another reason."""

    def __init__(self, title, lines=(), fix=""):
        super().__init__(title)
        self.title, self.lines, self.fix = title, tuple(lines), fix


@dataclass(frozen=True)
class Skip:
    process: str
    note: str


@dataclass(frozen=True)
class Merged:
    """A process whose launch is one with an earlier process: it starts with it."""

    process: str
    into: str


@dataclass
class Launching:
    """One ros2 launch to start, for one process or for several that share the launch."""

    processes: list
    launch: object
    chosen: list = field(default_factory=list)  # the nodes the launch argument is asked for
    extra: list = field(default_factory=list)
    overrides: list = field(default_factory=list)  # name:=value that replace an argument only
    joined: list = field(default_factory=list)  # nodes of the processes that share the launch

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
    steps: tuple  # Skip, Merged or the Launching of the process, in start order

    @property
    def launchings(self) -> list:
        return [s for s in self.steps if isinstance(s, Launching)]


class Planner:
    """Decides the steps for the processes in start order.

    alive(process) tells whether a launch of rover is still running for that process.
    words(process) gives the arguments it runs with, None when rover did not start it.
    """

    def __init__(self, processes, simulator, alive, words=lambda process: None):
        self._words = words
        self._processes = processes
        self._simulator = simulator
        self._alive = alive

    def plan(self, names, states, snapshot, extra=None) -> Plan:
        extra = extra or {}
        steps, pending = [], {}
        for name in names:
            if states[name].state in (UP, WAITING):
                self._refuse_other_arguments(name, extra.get(name, ()), extra.get("*", ()))
                steps.append(Skip(name, "already up, no copy started"))
                continue
            if self._alive(name):
                raise PlanError(
                    f"{name} was started and its nodes are not all up yet",
                    ["a second start would run its nodes twice"],
                    f"wait for it, or stop it: rover down {name}",
                )
            steps += self._process(name, snapshot, pending, extra.get(name, ()))
        overrides = list(extra.get("*", ()))
        for step in steps:
            if isinstance(step, Launching):
                step.overrides = overrides
        return Plan(tuple(steps))

    def _refuse_other_arguments(self, name, asked, everywhere):
        """PlanError when a running process would have to start again to get these arguments."""
        launches = self._processes.get(name).launches_for(self._simulator)
        known = {arg.split(":=", 1)[0] for launch in launches for arg in launch.args}
        # one that is for every launch counts only where it replaces an argument
        wanted = [*asked, *(given for given in everywhere if given.split(":=", 1)[0] in known)]
        if not wanted:
            return
        running = self._words(name)
        other = [given for given in dict.fromkeys(wanted) if given not in (running or ())]
        if other:
            why = "rover did not start it, so its arguments are not known"
            if running is not None:
                why = f"it was started with: {' '.join(running) or 'no arguments'}"
            raise PlanError(
                f"{name} already runs without {', '.join(other)}",
                [why],
                f"rover down {name}, then start it with the new arguments",
            )

    def _process(self, name, snapshot, pending, extra):
        found = []
        for launch in self._processes.get(name).launches_for(self._simulator):
            missing = [n for n in launch.nodes if not snapshot.has(n)]
            if not missing:
                continue
            if launch.key in pending:
                joined = pending[launch.key]
                self._join(joined, name, launch, missing, extra)
                found.append(Merged(name, joined.processes[0]))
                continue
            starting = self._launching(name, launch, missing, snapshot, extra)
            pending[launch.key] = starting
            found.append(starting)
        return found

    @staticmethod
    def _join(joined, name, launch, missing, extra):
        joined.processes.append(name)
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
                    "this holds until the launch files are split, one for each process",
                ],
                "stop the process that owns them first, then start both processes in one command",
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
