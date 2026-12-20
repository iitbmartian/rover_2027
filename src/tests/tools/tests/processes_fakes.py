"""Fakes for the process tests: a ROS graph that launches fill, programs, a shell and an output."""

from pathlib import Path

from app.output import PlainOutput
from stack.processes import Processes
from stack.runner import Runner, RunnerParts
from stack.state import StateFolder

REPO = Path(__file__).resolve().parents[4]


def load_processes() -> Processes:
    return Processes.load(REPO / "configs/stack/processes.yaml")


class World:
    """The graph and the programs together: a launch that starts adds its nodes to the graph."""

    INTERRUPT, TERMINATE = 2, 15

    def __init__(self, processes, simulator=""):
        self._processes = processes
        self._simulator = simulator
        self.nodes = []  # the graph, duplicates kept
        self.started = []  # the words of each launch
        self.pids = {}  # pid -> the nodes it started
        self.signals = []
        self.ignore_interrupt = False
        self.next_pid = 100
        self.dead_on_start = False

    # graph
    def snapshot(self):
        from stack.graph import Snapshot

        return Snapshot(f"/{n}" for n in self.nodes)

    # programs
    def start(self, words, log, env, cwd):
        self.started.append(list(words))
        self.next_pid += 1
        started = self._nodes_of(words)
        Path(log).write_text("starting\n")
        if not self.dead_on_start:
            self.nodes += started
            self.pids[self.next_pid] = started
        return self.next_pid

    def _nodes_of(self, words):
        package, file, *args = words[2:]
        for process in self._processes.names:
            for launch in self._processes.get(process).launches_for(self._simulator):
                if (launch.package, launch.file) != (package, file):
                    continue
                chosen = [a.split(":=", 1)[1] for a in args if a.startswith(f"{launch.argument}:=")]
                if launch.argument and chosen:
                    names = [n + launch.suffix for n in chosen[0].split(",")]
                    return [*names, *launch.always]
                return [*launch.nodes, *launch.also]
        return []

    def alive(self, pid):
        return pid in self.pids

    def group_alive(self, pid):
        return pid in self.pids

    def send(self, pid, number):
        self.signals.append((pid, number))
        if number == self.INTERRUPT and self.ignore_interrupt:
            return
        for node in self.pids.pop(pid, []):
            self.nodes.remove(node)


class FakeGraph:
    def __init__(self, world):
        self._world = world

    def snapshot(self):
        return self._world.snapshot()


class FakeRos:
    def __init__(self):
        self.missing_packages = set()
        self.ran = []

    def words(self, command):
        return ["ros", *command][1:]

    def output(self, command, domain=None, timeout=15.0):
        if command[:3] == ["ros2", "pkg", "prefix"]:
            return (1 if command[3] in self.missing_packages else 0), ""
        return 0, ""


class FakeShell:
    def __init__(self, dry_run=False):
        self.dry_run = dry_run
        self.repo = REPO
        self.shown = []

    def show(self, text):
        self.shown.append(text)

    def run(self, command, check=True):
        self.shown.append(" ".join(str(c) for c in command))
        return 0


class Records(PlainOutput):
    """PlainOutput that keeps what it prints."""

    def __init__(self):
        self.steps, self.errors, self.lines = [], [], []

    def line(self, text=""):
        self.lines.append(text)

    def step(self, name, state, note="", seconds=None):
        self.steps.append((name, state, note))

    def error(self, title, lines=(), fix="", log=""):
        self.errors.append((title, tuple(lines), fix, log))


class Rig:
    """A Runner with its fakes, state in a temporary folder."""

    def __init__(self, tmp_path, simulator="", dry_run=False, computer="pi"):
        self.processes = load_processes().placed(lambda _: (computer,))
        self.world = World(self.processes, simulator)
        self.out = Records()
        self.ros = FakeRos()
        self.shell = FakeShell(dry_run)
        self.state = StateFolder(tmp_path / "state")
        self.now = [0.0]
        parts = RunnerParts(
            self.processes,
            self.state,
            self.world,
            FakeGraph(self.world),
            self.ros,
            self.shell,
            self.out,
            10,
            simulator,
            {"repo": REPO, "computer": computer},
            clock=lambda: self.now[0],
            sleep=self.sleep,
        )
        self.parts = parts
        self.runner = Runner(parts)

    def sleep(self, seconds):
        self.now[0] += seconds

    def states(self):
        return {name: state for name, state, _ in self.out.steps}


def split_computers():
    """A rover whose processes are spread over three computers, all with an address."""
    from stack.computers import Computer, Computers

    found = [
        Computer("pi", ("can", "boards", "joints", "bench", "health"), "<pi-address>", "<user>"),
        Computer("jetson", ("camera", "health"), "<jetson-address>", "<user>"),
        Computer(
            "nuc",
            ("brake", "loops", "drive", "arm", "localization", "nav", "health"),
            "<nuc-address>",
        ),
        Computer("laptop", ("teleop",)),
    ]
    return Computers(found, 10, 42, "~/rover")
