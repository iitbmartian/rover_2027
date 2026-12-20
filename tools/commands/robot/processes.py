"""rover up|down|restart|status|logs: the processes of the rover, each on its computer."""

import argparse
import socket
import time
from pathlib import Path

from app.header import Header
from app.output import make_output
from stack.computers import Computers, ComputersError
from stack.graph import Graph
from stack.leftovers import Leftovers
from stack.processes import SIMULATORS, Processes, ProcessesError
from stack.remote import Remote
from stack.runner import Runner, RunnerParts
from stack.session import Session
from stack.state import Programs, StateFolder

from ..base import Command
from .up import UpCommand


class ProcessSession:
    """Builds the Session of one command line from the context and the arguments.

    Example:
        >>> ProcessSession(context, plain=True).session.status()
    """

    def __init__(self, context, sim="", computer="", plain=False, out=None):
        """out: another Output, such as the events of the panel; plain and rich pick one without."""
        self.out = out or make_output(plain)
        self.out.dry_run = context.shell.dry_run
        self.error = None
        self.session = None
        self.this = ""  # the name of this computer, once the processes are read
        settings = context.settings.processes
        try:
            processes = Processes.load(context.repo / settings.processes)
            computers = Computers.load(
                context.repo / settings.computers, Path(settings.addresses).expanduser()
            )
        except (ProcessesError, ComputersError) as error:
            self.error = str(error)
            return
        sim = sim or ""
        try:
            this = computers.this(computer)
        except ComputersError:
            this = ""
        self.this = this
        domain = computers.domain_for(sim)
        if self.out.rich:
            self.out.header = Header(context.repo, settings, this, sim).text()
        shell = context.shell
        named = computers.sim_computer if sim else (this or socket.gethostname())
        fields = {"repo": context.repo, "computer": named}
        parts = RunnerParts(
            processes,
            StateFolder(Path(settings.state).expanduser()),
            Programs(),
            Graph(context.ros, domain),
            context.ros,
            shell,
            self.out,
            domain,
            sim,
            fields,
            leftovers=Leftovers(context.repo),
        )
        runner = Runner(parts)
        self.session = Session(
            processes,
            computers,
            this,
            sim,
            runner,
            Remote(shell, computers),
            parts.graph,
            self.out,
        )
        self.processes, self.runner, self.parts = processes, runner, parts

    def fail(self) -> int:
        self.out.error(self.error, fix="check configs/stack and tools/config.yaml")
        return 1


class ProcessArguments:
    """The options the process commands share."""

    @staticmethod
    def add(parser, sim=True):
        if sim:
            parser.add_argument(
                "--sim",
                nargs="?",
                const="gazebo",
                choices=SIMULATORS,
                default="",
                help="run in a simulator instead of on the rover; gazebo when none is named",
            )
        parser.add_argument(
            "--here", action="store_true", help="only these processes, on this computer"
        )
        parser.add_argument("--computer", default="", help="the name of this computer")
        parser.add_argument("--plain", action="store_true", help="plain lines, for scripts")

    @staticmethod
    def between_computers(parser, *names):
        """Options that the leading computer gives to the others with --here; no help for them."""
        for name in names:
            if name in ("--clear", "--started"):
                parser.add_argument(name, action="store_true", help=argparse.SUPPRESS)
            else:
                parser.add_argument(name, help=argparse.SUPPRESS)

    @staticmethod
    def listed(text) -> list:
        return [word for word in (text or "").split(",") if word]

    @staticmethod
    def take_on(words) -> tuple:
        """(the other words, the computers) of words like nav on:laptop."""
        on = [w for w in words if w.lower().startswith("on:") and "=" not in w]
        return [w for w in words if w not in on], [w[3:].lower() for w in on]

    @staticmethod
    def split(words, members, only=None):
        """(process names, {process: launch arguments}) of words like boards wheels=fr.
        members(names) puts the processes of a system in its place. Those named get each
        argument; under "*" it replaces the same argument of every other launch,
        as gui=false does for the simulator that a process needs. only: "a,b", the processes a
        person named when the words come from another computer."""
        names = members([w for w in words if "=" not in w])
        pairs = [w.split("=", 1) for w in words if "=" in w]
        given = [f"{k.removesuffix(':')}:={v}" for k, v in pairs]  # name:=value is the same
        if not given:
            return names, {}
        named = names if only is None else ProcessArguments.listed(only)
        return names, {**{name: tuple(given) for name in named}, "*": tuple(given)}


class UpProcesses:
    """`rover up` with process names. Without a name, or with user@pi, it is the dashboard."""

    @staticmethod
    def wanted(words) -> bool:
        """True when the words name processes: the first is not an option and holds no @."""
        return bool(words) and not words[0].startswith("-") and "@" not in words[0]

    @staticmethod
    def add_plan(parser):
        parser.add_argument(
            "--plan", action="store_true", help="show the order and the computers, start nothing"
        )

    def __init__(self, context):
        self._context = context

    def run(self, words) -> int:
        parser = argparse.ArgumentParser(prog="rover up", description=UpCommand.__doc__)
        parser.add_argument("processes", nargs="*", help="processes, and name=value for the launch")
        UpProcesses.add_plan(parser)
        ProcessArguments.add(parser)
        ProcessArguments.between_computers(parser, "--needed", "--for")
        args = parser.parse_intermixed_args(words)  # name=value may follow an option
        built = ProcessSession(self._context, args.sim, args.computer, args.plain)
        if built.session is None:
            return built.fail()
        words, on = ProcessArguments.take_on(args.processes)
        members = built.processes.members
        names, extra = ProcessArguments.split(words, members, getattr(args, "for"))
        if len(on) > 1 or (on and args.here):
            parser.error("give on:<computer> once, and leave out --here")
        on = "".join(on)
        if args.plan:
            return built.session.plan(names, on)
        needed = ProcessArguments.listed(args.needed)
        return built.session.up(names, extra, args.here, needed, on)


class DownCommand(Command):
    """Stops the processes named, and the ones that only ran for them. No name: every process."""

    name = "down"
    group = "Robot"
    usage = "down [process ...] [--alone] [--sim gazebo|unity|mock] [--here]"
    description = "stop processes; the processes above keep running and report it"
    summary = "stop processes; none named: every process"
    see_also = ("up", "restart", "status")
    form_examples = {usage: ("rover down drive", "rover down")}

    def arguments(self, parser):
        parser.add_argument("processes", nargs="*", help="none: every process")
        parser.add_argument("--alone", action="store_true", help="leave what only ran for them")
        ProcessArguments.add(parser)
        ProcessArguments.between_computers(parser, "--gone", "--clear")

    def run(self, args) -> int:
        built = ProcessSession(self._context, args.sim, args.computer, args.plain)
        if built.session is None:
            return built.fail()
        gone = None if args.gone is None else ProcessArguments.listed(args.gone)
        names = built.processes.members(args.processes)
        return built.session.down(names, args.here, args.alone, gone, args.clear)


class RestartCommand(Command):
    """Stops the processes named, then starts them again. Only those."""

    name = "restart"
    group = "Robot"
    usage = "restart <process ...> [--sim gazebo|unity|mock] [--here]"
    description = "stop and start processes again"
    see_also = ("up", "down", "status")
    form_examples = {usage: ("rover restart drive",)}

    def arguments(self, parser):
        parser.add_argument("processes", nargs="+")
        ProcessArguments.add(parser)

    def run(self, args) -> int:
        built = ProcessSession(self._context, args.sim, args.computer, args.plain)
        if built.session is None:
            return built.fail()
        return built.session.restart(built.processes.members(args.processes), args.here)


class StatusCommand(Command):
    """The processes as a tree: up, partly up, waiting for a lower process, or down."""

    name = "status"
    group = "Robot"
    usage = "status [-v] [--watch] [--sim gazebo|unity|mock]"
    description = "the processes of the rover and their state; -v lists the nodes"
    summary = "the processes and their state"
    see_also = ("up", "down", "logs")
    form_examples = {usage: ("rover status -v", "rover status --watch")}

    def arguments(self, parser):
        parser.add_argument("-v", "--verbose", action="store_true", help="list the nodes")
        parser.add_argument("--watch", action="store_true", help="look again every few seconds")
        ProcessArguments.add(parser)
        ProcessArguments.between_computers(parser, "--started")

    def run(self, args) -> int:
        built = ProcessSession(self._context, args.sim, args.computer, args.plain)
        if built.session is None:
            return built.fail()
        if args.started:
            return built.session.started()
        watch = args.watch and not self._context.shell.dry_run
        try:
            with built.out.watching(watch):
                while True:
                    built.session.status(args.verbose)
                    if not watch:
                        return 0
                    time.sleep(built.processes.timing.poll * 2)
                    built.out.again()
        except KeyboardInterrupt:
            return 0  # Ctrl+C is how --watch ends


class LogsCommand(Command):
    """The log of a process started by rover: the last lines, or follow it."""

    name = "logs"
    group = "Robot"
    usage = "logs <process> [-f]"
    description = "the log of a process, on the computer that runs it"
    summary = "the log of a process"
    see_also = ("status", "up")
    form_examples = {usage: ("rover logs boards", "rover logs boards -f")}

    def arguments(self, parser):
        parser.add_argument("process")
        parser.add_argument("-f", "--follow", action="store_true")
        ProcessArguments.add(parser, sim=False)

    def run(self, args) -> int:
        built = ProcessSession(self._context, "", args.computer, args.plain)
        if built.session is None:
            return built.fail()
        return self._show(built, args)

    def _show(self, built, args) -> int:
        session, out = built.session, built.out
        members = built.processes.members([args.process])
        if len(members) > 1:
            out.error(f"{args.process} is {' and '.join(members)}", fix=f"rover logs {members[0]}")
            return 1
        (process,) = members
        try:
            built.processes.get(process)
        except ProcessesError as error:
            out.error(str(error))
            return 1
        try:
            code = session.logs_elsewhere(process, args.follow, args.here)
        except ComputersError as error:
            out.error(str(error))
            return 1
        if code is not None:
            return code
        log = session.log_file(process)
        if not log.exists() and not self._context.shell.dry_run:
            out.error(
                f"no log of {process} on this computer",
                fix=f"rover up {process}, or look on the computer that runs it",
            )
            return 1
        words = ["tail", "-n", "40", *(["-f"] if args.follow else []), str(log)]
        return self._context.shell.run(words, check=False)
