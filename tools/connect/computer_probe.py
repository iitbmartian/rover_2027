"""The list of `rover connect`: who answers, with which folder, branch and clock."""

import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

from .ssh_command import SSH_FAILED, SshCommand

CLOCK_SLACK = 5.0  # s: the connection itself takes a moment


@dataclass(frozen=True)
class Row:
    """One line of the list."""

    name: str
    answers: bool
    note: str


class ComputerProbe:
    """Asks every computer at the same time; it only reads.

    Example:
        >>> ComputerProbe(computers, "laptop", waiter).rows()
        [Row('pi', True, '~/rover_2027  branch main  clock ok'), ...]
    """

    def __init__(self, computers, this, waiter, run=subprocess.run, clock=time.time):
        self._computers, self._this, self._waiter = computers, this, waiter
        self._run, self._clock = run, clock

    def rows(self) -> list:
        network = self._computers.network
        with ThreadPoolExecutor(max_workers=16) as pool:
            computers = pool.map(self.computer, self._computers.names)
            gear = pool.map(self.gear, network.gear) if network.prefix else ()
            return [*computers, *gear]

    def computer(self, name) -> Row:
        computer = self._computers.get(name)
        if name == self._this:
            return Row(name, True, "this computer")
        if not computer.address:
            return Row(name, False, "no address yet")
        if not self._waiter.answers(computer.address):
            return Row(name, False, "no answer")
        folder = self._computers.checkout_on(name)
        script = (
            f"cd {SshCommand.folder(folder)} 2>/dev/null && echo folder=yes && "
            'echo "branch=$(git rev-parse --abbrev-ref HEAD 2>/dev/null)"; '
            'echo "clock=$(date +%s)"'
        )
        try:
            done = self._run(
                SshCommand(computer.target).run(script), capture_output=True, text=True, timeout=10
            )
        except (OSError, subprocess.TimeoutExpired):
            return Row(name, False, "answers, but SSH does not")
        if done.returncode == SSH_FAILED:
            why = (done.stderr.strip().splitlines() or ["ssh failed"])[-1]
            return Row(name, False, f"answers, but no login ({why}): rover connect --setup {name}")
        found = dict(line.split("=", 1) for line in done.stdout.splitlines() if "=" in line)
        return Row(name, True, "  ".join(self._facts(folder, found)))

    def _facts(self, folder, found) -> list:
        if "folder" not in found:
            facts = [f"no folder {folder}"]
        else:
            facts = [folder, f"branch {found['branch']}" if found.get("branch") else "a copy"]
        if found.get("clock", "").isdigit():
            facts.append(self.clock_words(self._clock() - int(found["clock"])))
        return facts

    @staticmethod
    def clock_words(behind) -> str:
        """behind: s the other clock is behind this one."""
        size = abs(behind)
        if size <= CLOCK_SLACK:
            return "clock ok"
        amount = f"{size / 3600:.0f} h" if size >= 5400 else f"{size / 60:.0f} min"
        amount = f"{size:.0f} s" if size < 90 else amount
        return f"clock {amount} {'behind' if behind > 0 else 'ahead'}"

    def gear(self, name) -> Row:
        network = self._computers.network
        words = ["ping", "-c", "1", "-W", "1", network.address(network.gear[name])]
        try:
            answers = self._run(words, capture_output=True, text=True, timeout=5).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            answers = False
        return Row(name, answers, "answers" if answers else "no answer")
