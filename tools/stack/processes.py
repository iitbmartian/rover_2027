"""The processes of configs/stack/processes.yaml: their launch files, nodes and what they need."""

from dataclasses import dataclass, field, replace
from pathlib import Path

import yaml

SIMULATORS = ("gazebo", "unity", "mock")  # what can take the place of the rover
HERE = "{computer}"  # in a node name: one node for each computer that runs the process


class ProcessesError(Exception):
    """processes.yaml is wrong, or a process asked for does not exist."""


@dataclass(frozen=True)
class Launch:
    """One ros2 launch file of a process.

    Example:
        Launch("rover_bringup", "mobility.launch.py", ("parameters:=gazebo",),
               ("wheel_controller",), argument="drive_nodes")
    """

    package: str
    file: str
    args: tuple = ()
    nodes: tuple = ()  # the nodes of this launch the process must have
    argument: str = ""  # the launch argument that chooses the nodes, "" for none
    selects: tuple = ()  # the nodes `argument` can choose
    also: tuple = ()  # nodes the launch starts whatever `argument` says, of another process
    only: str = ""  # one of SIMULATORS
    requires: str = ""  # a ROS package that has to be installed
    sim: dict = field(
        default_factory=dict
    )  # simulator -> {"package", "file", "args", "nodes", "also"}
    suffix: str = ""  # the ending of a node name that `argument` leaves out: fr_board -> fr
    once_on: str = ""  # the computer of the nodes whose name has no {computer}; "" is any

    @property
    def key(self) -> tuple:
        """What makes two launches one: the same file and the same arguments."""
        return (self.package, self.file, tuple(sorted(self.args)))

    @property
    def always(self) -> tuple:
        """The nodes this launch starts however it is asked."""
        if not self.argument:
            return self.also
        return tuple(n for n in self.nodes if n not in self.selects) + self.also

    def for_simulator(self, simulator) -> "Launch":
        """The launch as it runs against a simulator."""
        change = self.sim.get(simulator) if simulator else None
        if not change:
            return self
        names = {a.split(":=")[0] for a in change.get("args", ())}
        kept = tuple(a for a in self.args if a.split(":=")[0] not in names)
        nodes = tuple(change.get("nodes", self.nodes))
        selects = (
            tuple(n for n in self.selects if n in nodes) if "nodes" in change else self.selects
        )
        return Launch(
            change.get("package", self.package),
            change.get("file", self.file),
            kept + tuple(change.get("args", ())),
            nodes,
            self.argument,
            selects,
            tuple(change.get("also", self.also)),
            self.only,
            self.requires,
            {},
            self.suffix,
            self.once_on,
        )

    def placed(self, places, simulator="") -> "Launch | None":
        """The launch for the computers `places`: a node named with {computer} becomes one node
        for each of them, and the others stay only where `once_on` is (anywhere on a simulator).
        None when no node is left.

        Example:
            >>> Launch("p", "f", nodes=("a", "m_{computer}"), once_on="pi").placed(("jetson",))
            ... # its nodes are ("m_jetson",)
        """
        home = not self.once_on or bool(simulator) or self.once_on in places

        def expand(names):
            found = []
            for name in names:
                if HERE in name:
                    found += [name.replace(HERE, place) for place in places]
                elif home:
                    found.append(name)
            return tuple(found)

        nodes = expand(self.nodes)
        if not nodes:
            return None
        return replace(
            self,
            nodes=nodes,
            selects=expand(self.selects),
            also=expand(self.also) if home else (),
        )

    def with_argument(self, value) -> tuple:
        """The launch arguments, with the node choice when there is one."""
        extra = (f"{self.argument}:={value}",) if self.argument and value else ()
        return self.args + extra


@dataclass(frozen=True)
class Process:
    name: str
    description: str
    needs: tuple
    launches: tuple
    stands_in_for: tuple = ()
    uses: tuple = ()  # what its computer must provide, such as can
    places: "tuple | None" = None  # the computers {computer} stands for; None: not placed yet

    @property
    def nodes(self) -> tuple:
        return tuple(n for launch in self.launches_for("") for n in launch.nodes)

    @property
    def per_computer(self) -> bool:
        """Whether a node of this process is named after the computer that runs it."""
        return any(HERE in n for launch in self.launches for n in launch.nodes)

    def launches_for(self, simulator) -> tuple:
        """The launches that run against this simulator ("" for the rover)."""
        found = (
            launch.for_simulator(simulator)
            for launch in self.launches
            if not launch.only or launch.only == simulator
        )
        found = tuple(launch for launch in found if launch.nodes)
        if self.places is None:
            return found
        return tuple(p for p in (launch.placed(self.places, simulator) for launch in found) if p)

    def nodes_for(self, simulator) -> tuple:
        return tuple(n for launch in self.launches_for(simulator) for n in launch.nodes)


@dataclass(frozen=True)
class Timing:
    start_wait: float
    stop_wait: float
    poll: float


class Processes:
    """Every process, checked: no unknown need, no cycle.

    Example:
        >>> processes = Processes.load(Path("configs/stack/processes.yaml"))
        >>> processes.start_order(["boards"])
        ['can', 'boards']
    """

    def __init__(self, processes, timing, default=(), systems=None):
        """systems: {name: the processes it stands for}."""
        self._processes = {process.name: process for process in processes}
        self.systems = {name: tuple(members) for name, members in (systems or {}).items()}
        self.timing = timing
        self.default = tuple(default)
        self._check()

    @classmethod
    def load(cls, path: Path):
        if not path.is_file():
            raise ProcessesError(f"{path} is missing")
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        try:
            processes = [cls._process(name, body) for name, body in data["processes"].items()]
            timing = Timing(*(float(data[k]) for k in ("start_wait", "stop_wait", "poll")))
            return cls(processes, timing, data.get("default", ()), data.get("systems"))
        except (KeyError, TypeError, AttributeError) as error:
            raise ProcessesError(f"{path}: {error!r} is missing or of the wrong kind") from error

    @staticmethod
    def _process(name, body):
        launches = tuple(Processes._launch(entry) for entry in body["launch"])
        return Process(
            name,
            body.get("description", name),
            tuple(body["needs"]),
            launches,
            tuple(body.get("stands_in_for", ())),
            tuple(body.get("uses", ())),
        )

    @staticmethod
    def _launch(entry):
        nodes = tuple(entry["nodes"])
        return Launch(
            entry["package"],
            entry["file"],
            tuple(entry.get("args", ())),
            nodes,
            entry.get("argument", ""),
            tuple(entry.get("selects", nodes)),
            tuple(entry.get("also", ())),
            entry.get("only", ""),
            entry.get("requires", ""),
            dict(entry.get("sim", {})),
            entry.get("suffix", ""),
            entry.get("once_on", ""),
        )

    def _check(self):
        for process in self._processes.values():
            for need in process.needs:
                if need not in self._processes:
                    raise ProcessesError(f"{process.name} needs {need}, which is not a process")
        for stand in (s for process in self._processes.values() for s in process.stands_in_for):
            if stand not in self._processes:
                raise ProcessesError(f"a process stands in for {stand}, which is not a process")
        self._check_systems()
        self._refuse_cycles()
        for target in ("", *SIMULATORS):
            self._refuse_two_owners(target)

    def _check_systems(self):
        for system, members in self.systems.items():
            if system in self._processes:
                raise ProcessesError(f"{system} is a process and a system: rename the system")
            if not members:  # `rover down` with no process stops every one
                raise ProcessesError(f"the system {system} has no process")
            for name in members:
                if name not in self._processes:
                    raise ProcessesError(f"the system {system} has {name}, which is not a process")

    def _refuse_two_owners(self, target):
        """A node belongs to one process; the others list it under `also`."""
        owners = {}
        for process in self._processes.values():
            if process.name in self.stand_ins() if target else process.stands_in_for:
                continue  # on a simulator it is replaced; the simulator is no part of the rover
            for node in process.nodes_for(target):
                owner = owners.setdefault(node, process.name)
                if owner != process.name:
                    raise ProcessesError(
                        f"{node} belongs to {owner} and to {process.name}"
                        f"{f' on {target}' if target else ''}: keep it in one, the other lists it "
                        "under also"
                    )

    def _refuse_cycles(self):
        done, path = set(), []

        def visit(name):
            if name in path:
                loop = " -> ".join([*path[path.index(name) :], name])
                raise ProcessesError(f"processes need each other in a circle: {loop}")
            if name in done:
                return
            path.append(name)
            for need in self._processes[name].needs:
                visit(need)
            path.pop()
            done.add(name)

        for name in self._processes:
            visit(name)

    def placed(self, places_of):
        """The processes with {computer} filled in: places_of(process) gives the computers it
        is read or started on, as `computers.runs` does."""
        processes = [
            replace(lv, places=tuple(places_of(lv.name))) for lv in self._processes.values()
        ]
        return Processes(processes, self.timing, self.default, self.systems)

    @property
    def names(self) -> tuple:
        return tuple(self._processes)

    def get(self, name) -> Process:
        if name not in self._processes:
            systems = f"; the systems are {', '.join(self.systems)}" if self.systems else ""
            raise ProcessesError(
                f"{name} is not a process; the processes are {', '.join(self._processes)}{systems}"
            )
        return self._processes[name]

    def members(self, names) -> list:
        """The names with each system replaced by its processes, once each: autonomy and arm give
        localization, nav and arm."""
        found = [member for name in names for member in self.systems.get(name, (name,))]
        return list(dict.fromkeys(found))

    def check_names(self, names):
        for name in names:
            self.get(name)

    def needs_of(self, name, simulator="") -> tuple:
        """The processes a process needs. On a simulator, the sim process takes the
        place of the processes it stands in for."""
        process = self.get(name)
        if not simulator or process.name == "sim":
            return process.needs
        replaced = set(self.stand_ins())
        needs = [self._replacement(n) if n in replaced else n for n in process.needs]
        return tuple(n for n in dict.fromkeys(needs) if self._exists(n, simulator))

    def _exists(self, name, simulator) -> bool:
        """Whether it has something to start: the mock has no process for the simulator."""
        return bool(self.get(name).launches_for(simulator))

    def stand_ins(self) -> dict:
        """{process: the process that replaces it on a simulator}."""
        return {s: lv.name for lv in self._processes.values() for s in lv.stands_in_for}

    def _replacement(self, name):
        return self.stand_ins()[name]

    def start_order(self, names, simulator="") -> list:
        """The processes named and what they need, bottom first; the file's order breaks ties.

        On a simulator the processes it stands in for are left out and it comes first."""
        self.check_names(names)
        wanted = set()

        def add(name):
            if name in wanted:
                return
            if simulator and name in self.stand_ins():
                name = self._replacement(name)
                if name in wanted or not self._exists(name, simulator):
                    return
            wanted.add(name)
            for need in self.needs_of(name, simulator):
                add(need)

        for name in names:
            if simulator and not self._exists(name, simulator):
                raise ProcessesError(f"{name} has nothing to start on {simulator}")
            add(name)
        ordered, placed = [], set()
        while len(ordered) < len(wanted):
            ready = [
                n
                for n in self._processes
                if n in wanted
                and n not in placed
                and all(m in placed for m in self.needs_of(n, simulator))
            ]
            ordered.append(ready[0])
            placed.add(ready[0])
        return ordered

    def stop_order(self, names) -> list:
        """Top first: the processes named only, never those they need or those that need them."""
        self.check_names(names)
        return list(reversed(self._in_file_order(names)))

    def _in_file_order(self, names):
        order = self.start_order(self.names)
        return [n for n in order if n in set(names)]

    def tree(self) -> list:
        """[(process name, depth)], each process under the first process it needs."""
        children = {name: [] for name in self._processes}
        roots = []
        for name, process in self._processes.items():
            (children[process.needs[0]] if process.needs else roots).append(name)
        rows = []

        def walk(name, depth):
            rows.append((name, depth))
            for child in children[name]:
                walk(child, depth + 1)

        for root in roots:
            walk(root, 0)
        return rows
