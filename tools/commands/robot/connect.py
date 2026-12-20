"""rover connect: the shell of a rover computer, the list of them, and the setup of this laptop."""

from app.output import make_output
from connect.computer_probe import ComputerProbe
from connect.keys import Keys
from connect.profiles import Profiles
from connect.setup import ConnectSetup
from connect.ssh_command import SshCommand
from connect.waiter import Waiter
from stack.network import ComputersError

from ..base import Command


class ConnectCommand(Command):
    """Opens the shell of a computer, waiting while it boots. No name: the list of computers.

    --setup, once per laptop: asks for the network, the user and the folder, makes a key and
    installs it. Run it again when an address changes.

    Example: rover connect --setup pi; rover connect pi; rover connect
    """

    name = "connect"
    group = "Robot"
    usage = "connect [computer] [--setup] [--wait <seconds>]"
    description = "open the shell of a rover computer, or list which ones answer"
    summary = "the shell of a rover computer, or the list"
    see_also = ("up", "status", "logs")

    def arguments(self, parser):
        parser.add_argument("computer", nargs="?", default="", help="none: list them")
        parser.add_argument("--setup", action="store_true", help="addresses, SSH files and key")
        parser.add_argument("--wait", type=float, default=120.0, help="s to wait while it boots")

    def run(self, args) -> int:
        out, profiles, waiter = make_output(), Profiles.of(self._context.repo), Waiter()
        try:
            if args.setup:
                return self._setup(args.computer, profiles, waiter, out)
            if args.computer:
                return self._shell(args, profiles.computers(), waiter, out)
            return self._list(profiles.computers(), waiter, out)
        except ComputersError as error:
            out.error(str(error))
            return 1
        except KeyboardInterrupt:
            return 130

    def _setup(self, name, profiles, waiter, out) -> int:
        shell = self._context.shell
        if shell.dry_run:
            for path in (profiles.own.path, profiles.ssh.path, profiles.ssh.folder / "config"):
                shell.show(f"write {path}")
            return 0
        keys = Keys(profiles.ssh.folder, lambda words: shell.run(words, check=False))
        return ConnectSetup(profiles, keys, waiter, out).run(name)

    def _shell(self, args, computers, waiter, out) -> int:
        name = args.computer
        if name in computers.network.gear:
            out.error(f"{name} has no shell", fix="rover connect, to see whether it answers")
            return 1
        if name == self._this(computers):
            out.error(f"this computer is {name}")
            return 1
        computer = computers.reach(name)
        folder = computers.checkout_on(name)
        there = SshCommand.folder(folder)
        command = SshCommand(computer.target).terminal(
            f'cd {there} || echo "no folder here for the repository"; exec "$SHELL" -l'
        )
        if not self._context.shell.dry_run and not self._reached(
            computer, args.wait, computers, waiter, out
        ):
            return 1
        return self._context.shell.run(command, check=False)

    @staticmethod
    def _reached(computer, limit, computers, waiter, out) -> bool:
        address, network = computer.address, computers.network
        if waiter.answers(address):
            return True
        if network.holds(address) and not network.holds(waiter.source(address)):
            out.error(
                f"{computer.name} does not answer: this computer is not on the rover network "
                f"({network.prefix}.x)",
                fix="join the network of the rover, then try again",
            )
            return False
        if waiter.wait(address, limit, lambda s: out.line(f"{computer.name}: waiting, {s:.0f} s")):
            return True
        out.error(f"{computer.name} did not answer in {limit:.0f} s", fix="is it on?")
        return False

    @staticmethod
    def _this(computers) -> str:
        try:
            return computers.this()
        except ComputersError:
            return ""

    def _list(self, computers, waiter, out) -> int:
        if self._context.shell.dry_run:
            return 0
        for row in ComputerProbe(computers, self._this(computers), waiter).rows():
            out.line(f"{'up' if row.answers else '--'}  {row.name:<13} {row.note}")
        if not computers.network.prefix:
            out.line("the network is not set here: rover connect --setup")
        return 0
