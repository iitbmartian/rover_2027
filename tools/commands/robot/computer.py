"""rover run, copy, sync, reboot and shutdown: what one rover computer does from here."""

import re
import shlex
import sys

from app.output import make_output
from code_sync.laptop import LaptopSync, Settings, Wish
from code_sync.remote import Remote
from code_sync.store import StoreError
from connect.far_programs import running_from
from connect.profiles import Profiles
from connect.ssh_command import SSH_FAILED, SshCommand
from stack.network import ComputersError

from ..base import Command

FAR = re.compile(r"([a-z][a-z0-9_]*):(.*)", re.DOTALL)  # pi:bags/today


class ComputerCommand(Command):
    """Base of the commands that act on one computer: they say what is wrong the same way."""

    group = "Robot"

    def run(self, args) -> int:
        try:
            profiles = Profiles.of(self._context.repo)
            return self.act(args, profiles.computers())
        except ComputersError as error:
            make_output().error(str(error))
            return 1

    def act(self, args, computers) -> int:
        raise NotImplementedError

    def _do(self, command) -> int:
        return self._context.shell.run(command, check=False)


class RunCommand(ComputerCommand):
    """Runs one command on a computer, in its folder of the repository.

    Several words arrive there as typed; one quoted text is read by the shell of that computer.

    Example: rover run pi -- git status; rover run pi -- 'ls ~/bags | tail'
    """

    name = "run"
    usage = "run <computer> -- <command ...>"
    description = "run one command on a rover computer, in its folder of the repository"
    summary = "one command on a rover computer"
    passthrough = True
    see_also = ("connect", "copy")

    def documented(self, parser):
        parser.add_argument("computer")
        parser.add_argument("command", nargs="+", help="after --, as you would type it there")

    def act(self, args, computers) -> int:
        name, *words = args.words or [""]
        words = words[1:] if words[:1] == ["--"] else words
        if not name or name.startswith("-") or not words:
            raise ComputersError("say where and what: rover run pi -- <command>")
        computer = computers.reach(name)
        script = words[0] if len(words) == 1 else shlex.join(words)
        far = f"cd {SshCommand.folder(computers.checkout_on(name))} && {script}"
        ssh = SshCommand(computer.target, ask=True)
        # a terminal only for a person: in a pipe it would change the line endings
        person = sys.stdin.isatty() and sys.stdout.isatty()
        return self._do(ssh.terminal(far) if person else ssh.run(far))


class CopyCommand(ComputerCommand):
    """Copies files or folders to or from a computer, and goes on where a broken copy stopped.

    A path there starts at the home folder. A file of the same name is replaced, as scp does.

    Example: rover copy pi:bags/today ./bags/; rover copy notes.txt pi:
    """

    name = "copy"
    usage = "copy <from> <to>"
    description = "copy files to or from a rover computer: pi:<path> is a path there"
    summary = "files to or from a rover computer"
    see_also = ("run", "sync")

    def arguments(self, parser):
        parser.add_argument("source", metavar="from", help="a path here, or pi:<path>")
        parser.add_argument("target", metavar="to", help="a path here, or pi:<path>")

    def act(self, args, computers) -> int:
        ends = [self._end(text, computers) for text in (args.source, args.target)]
        far = [end for end, computer in ends if computer]
        if len(far) != 1:
            raise ComputersError("one end is there and one is here: rover copy pi:<from> <to>")
        computer = next(computer for _, computer in ends if computer)
        options = ["-a", "-h", "--partial-dir=.rover-partial", "--info=progress2"]
        shell = SshCommand(computer.target, ask=True).shell
        return self._do(["rsync", *options, "-e", shell, "--", *(end for end, _ in ends)])

    @staticmethod
    def _end(text, computers) -> tuple:
        """(the path as rsync takes it, the computer or None for a path here)."""
        found = FAR.fullmatch(text)
        if not found:
            return text, None
        computer = computers.reach(found.group(1))
        return f"{computer.target}:{found.group(2)}", computer


class SyncCommand(ComputerCommand):
    """Brings this checkout and the rover computers to one version, over the primary computer.

    It first takes what is newer there, then sends what changed here; changes in other lines of one
    file are joined. The primary hands the version to its copies, and each builds what changed. It
    lists everything and asks before it changes a file. While rover programs run on a computer, that
    one waits: sync again afterwards. A file made on a rover computer by hand is copied aside.

    With --direct it copies straight to one computer, for when the primary is broken.

    Example: rover sync -n; rover sync; rover sync pi --direct
    """

    name = "sync"
    usage = (
        "sync [-n] [--all] [--no-build] [--yes] [--force] [--first send|take] | "
        "sync <computer> --direct"
    )
    description = "bring this checkout and the rover computers to one version, and build"
    summary = "one version of the code on every computer"
    see_also = ("connect", "run")

    def arguments(self, parser):
        parser.add_argument("computer", nargs="?", default="")
        parser.add_argument("-n", "--preview", action="store_true", help="only list the changes")
        parser.add_argument("--all", action="store_true", help="build every package")
        parser.add_argument("--no-build", action="store_true", help="copy only")
        parser.add_argument("--yes", action="store_true", help="do not ask")
        parser.add_argument("--force", action="store_true", help="also while the rover runs there")
        parser.add_argument(
            "--first",
            choices=("send", "take"),
            default="",
            help="for a folder that never synced: which side counts where files differ",
        )
        parser.add_argument(
            "--direct", action="store_true", help="to this computer alone, without the primary"
        )

    def act(self, args, computers) -> int:
        if args.direct or not computers.primary:
            return self._direct(args, computers)
        if args.computer not in ("", computers.primary):
            raise ComputersError(
                f"{args.computer} takes its code from {computers.primary}: rover sync brings it "
                f"there. With a broken {computers.primary}: rover sync {args.computer} --direct"
            )
        try:
            return self._over_primary(args, computers)
        except StoreError as error:
            raise ComputersError(str(error)) from error

    def _direct(self, args, computers) -> int:
        name = args.computer or "pi"
        computers.reach(name)
        given = {"-n": args.preview, "--all": args.all, "--no-build": args.no_build}
        given |= {"--yes": args.yes, "--force": args.force}
        options = [option for option, wanted in given.items() if wanted]
        script = self._context.repo / "tools" / "pi" / "sync.py"
        return self._do([self._context.python, script, "--computer", name, *options])

    def _over_primary(self, args, computers) -> int:
        repo = self._context.repo
        settings = Settings.load(repo / "configs" / "stack" / "sync.yaml")
        primary = computers.reach(computers.primary)
        copies = [computers.get(name) for name in settings.copies if name != primary.name]
        say = make_output().line
        if self._context.shell.dry_run:
            say(f"sync with {primary.target}, which hands on to {', '.join(settings.copies)}")
            return 0
        sync = LaptopSync(
            repo,
            settings,
            {"name": primary.name, "checkout": computers.checkout_on(primary.name)},
            [
                {"name": c.name, "target": c.target, "checkout": computers.checkout_on(c.name)}
                for c in copies
            ],
            Remote(primary.target, ask=True),
            say,
        )
        wish = Wish(args.preview, args.yes, args.force, not args.no_build, args.all, args.first)
        return sync.run(wish)


class PowerCommand(ComputerCommand):
    """Base of reboot and shutdown: a person says yes, and nothing of the rover runs there."""

    ACTION = ""  # of systemctl
    AFTER = ""

    def arguments(self, parser):
        parser.add_argument("computer")
        parser.add_argument("--force", action="store_true", help="also while the rover runs there")

    def act(self, args, computers) -> int:
        name, out = args.computer, make_output()
        computer = computers.reach(name)
        command = SshCommand(computer.target).terminal(f"sudo systemctl {self.ACTION}")
        if self._context.shell.dry_run:
            return self._do(command)
        running = running_from(computer.target, computers.checkout_on(name))
        if running:
            out.line(f"running on {name}: {', '.join(running)}")
            if not args.force:
                raise ComputersError(f"{name} stays on: stop them with rover down, or use --force")
        if not self._agreed(f"{self.name} {name}? [y/N] "):
            out.line(f"{name} stays on")
            return 1
        code = self._do(command)
        if code not in (0, SSH_FAILED):  # ssh loses the computer as it goes off
            return code
        out.line(f"{name}: {self.AFTER.format(name=name)}")
        return 0

    @staticmethod
    def _agreed(question) -> bool:
        try:
            return input(question).strip().lower() in ("y", "yes")
        except EOFError as error:
            raise ComputersError("it asks first: run it in a terminal") from error


class RebootCommand(PowerCommand):
    """Starts a rover computer again, after a yes. It asks for the password of that computer.

    It refuses while rover programs run there: stop them with rover down.

    Example: rover reboot pi; rover connect pi
    """

    name = "reboot"
    usage = "reboot <computer> [--force]"
    description = "start a rover computer again; it asks first"
    summary = "start a rover computer again"
    see_also = ("connect", "shutdown")
    ACTION = "reboot"
    AFTER = "asked to reboot. rover connect {name} waits until it is back"


class ShutdownCommand(PowerCommand):
    """Turns a rover computer off, after a yes. It asks for the password of that computer.

    It refuses while rover programs run there: stop them with rover down. Only a person at the
    rover can turn it on again.

    Example: rover shutdown pi
    """

    name = "shutdown"
    usage = "shutdown <computer> [--force]"
    description = "turn a rover computer off; it asks first"
    summary = "turn a rover computer off"
    see_also = ("connect", "reboot")
    ACTION = "poweroff"
    AFTER = "asked to turn off. Wait for its light before you cut the power"
