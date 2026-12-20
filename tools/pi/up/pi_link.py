"""Talks to the rover computer over SSH: what runs there, and its rover.sh. No ROS."""

import hashlib
import re
import shlex
import subprocess
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

from connect.ssh_command import SSH_FAILED, SshCommand

DRIVING = ("hardware", "teleop", "mobility")  # the parts that make the whole stack
DIFFERS = 3  # the exit code of a file there that is not the one expected
NODE = re.compile(r"[a-z][a-z0-9_]{0,60}")


class LinkError(Exception):
    """The Pi did not do what was asked; the text is for the operator."""


@dataclass(frozen=True)
class PiState:
    """What runs on the Pi at one moment.

    Example:
        PiState(reachable=False, problem="no route to host")
    """

    reachable: bool = False
    problem: str = "not asked yet"
    can: dict = field(default_factory=dict)  # interface: up, down or missing
    parts: dict = field(default_factory=dict)  # part of rover.sh: its launch runs
    loops: bool = False  # mobility runs for the bench: wheel loops alone
    own_joystick: bool = False  # the teleop was started with a gamepad on the Pi
    recording: bool = False
    clock_behind: float = 0.0  # s the Pi's clock is behind this laptop's

    @property
    def drives(self):
        """The whole stack runs, not a part of it for the bench."""
        return all(self.parts.get(part) for part in DRIVING) and not self.loops


class PiLink:
    """One shared SSH connection to the Pi.

    Example:
        link = PiLink("pi@192.168.1.5", values)
        link.probe().parts["mobility"]
        link.script(["start", "boards"], print)
    """

    def __init__(self, host, values, run=subprocess.run, popen=subprocess.Popen):
        if not SshCommand.valid(host):
            raise LinkError(f"'{host}' is not user@address")
        self.host = host
        self._values = values
        self._run, self._popen = run, popen

    def ssh(self, script):
        """The command line that runs a shell script on the Pi."""
        return SshCommand(self.host).run(script)

    # -- what runs -----------------------------------------------------------------------------
    def _probe_script(self):
        values = self._values
        # [r]os2: pgrep must not find the shell that runs this script
        checks = {f"part {p}": f"[r]os2 launch {e}( |$)" for p, e in values["parts"].items()}
        checks["loops"] = "[r]os2 launch rover_bringup mobility.launch.py .*drive_nodes:="
        checks["own_joystick"] = "[r]os2 launch rover_teleop teleop.launch.py .*input:=joy"
        checks["recording"] = "[r]ecord_bag.py"
        lines = [
            f"if [ ! -e /sys/class/net/{bus} ]; then echo 'can {bus}=missing'; "
            f"elif ip link show {bus} | grep -q 'state UP'; then echo 'can {bus}=up'; "
            f"else echo 'can {bus}=down'; fi"
            for bus in values["can"]
        ]
        lines += [
            f"if pgrep -f {shlex.quote(pattern)} >/dev/null; then echo '{name}=yes'; "
            f"else echo '{name}=no'; fi"
            for name, pattern in checks.items()
        ]
        lines.append('echo "clock=$(date +%s)"')
        return "; ".join(lines)

    def probe(self):
        """The PiState now. Never raises."""
        try:
            done = self._run(
                self.ssh(self._probe_script()), capture_output=True, text=True, timeout=8
            )
        except (OSError, subprocess.TimeoutExpired):
            return PiState(problem=f"no answer from {self.host}")
        if done.returncode == SSH_FAILED:
            last = (done.stderr.strip().splitlines() or ["ssh failed"])[-1]
            return PiState(problem=last)
        return self.parse(done.stdout)

    @staticmethod
    def parse(text, now=None):
        """The PiState in the lines of the probe script."""
        found = dict(line.split("=", 1) for line in text.splitlines() if "=" in line)

        def group(prefix):
            start = prefix + " "
            return {k[len(start) :]: v for k, v in found.items() if k.startswith(start)}

        return PiState(
            reachable=True,
            problem="",
            can=group("can"),
            parts={name: v == "yes" for name, v in group("part").items()},
            loops=found.get("loops") == "yes",
            own_joystick=found.get("own_joystick") == "yes",
            recording=found.get("recording") == "yes",
            clock_behind=(now or time.time()) - float(found["clock"]) if "clock" in found else 0.0,
        )

    def store(self, path, before, after):
        """Bring a save from `before` to `after` into the same file of the Pi's checkout. When the
        Pi's file has other values too, only the changed lines go into it, and not at all when it
        has those lines changed as well. Returns a problem in words, "" when done."""
        done = self._swap(path, before, after)
        if done.returncode == DIFFERS:
            there = self._there(f"cat {shlex.quote(path)}")
            merged = None if there.returncode else self.merge(there.stdout, before, after)
            if merged is None:
                return f"the Pi has other values in the same lines of {path}: run `rover sync`"
            done = self._swap(path, there.stdout, merged)
        if done.returncode == SSH_FAILED:
            return f"no answer from {self.host}"
        return done.stderr.strip()[-120:] or "the Pi refused it" if done.returncode else ""

    def _swap(self, path, before, after):
        """Replace the file there if it holds `before`; DIFFERS when it holds something else."""
        old, new = (hashlib.sha256(text.encode()).hexdigest() for text in (before, after))
        name = shlex.quote(path)
        return self._there(
            f"has=$(sha256sum {name} | cut -d' ' -f1)"
            f' && {{ [ "$has" = {new} ] && exit 0; [ "$has" = {old} ] || exit {DIFFERS}; }};'
            f" [ $? = 0 ] || exit 4; cat >{name}.new && chmod --reference={name} {name}.new"
            f" && mv {name}.new {name}",
            after,
        )

    def _there(self, script, text=""):
        """Run a short script in the Pi's checkout; no answer is SSH_FAILED."""
        line = self.ssh(f"cd {SshCommand.folder(self._values['pi_repo'])} && {script}")
        try:
            return self._run(line, input=text, capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired):
            return subprocess.CompletedProcess(line, SSH_FAILED, "", "")

    @staticmethod
    def merge(there, before, after):
        """`there` with the change from `before` to `after`; None when both changed a line."""
        with tempfile.TemporaryDirectory() as folder:
            names = [Path(folder, name) for name in ("there", "before", "after")]
            for name, text in zip(names, (there, before, after), strict=True):
                name.write_text(text, encoding="utf-8")
            done = subprocess.run(
                ["git", "merge-file", "-p", *map(str, names)], capture_output=True, text=True
            )
        return None if done.returncode else done.stdout

    # -- actions -------------------------------------------------------------------------------
    def command(self, script, say):
        """Run a script on the Pi, every output line to say(); its exit code."""
        process = self._popen(
            self.ssh(script),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors="replace",
        )
        with process.stdout:
            for line in process.stdout:
                say(line.rstrip())
        code = process.wait()
        if code == SSH_FAILED:
            raise LinkError("the link to the Pi dropped. What was started there may still run")
        return code

    def in_checkout(self, command, say):
        """Run a command in the Pi's checkout, in the rover's ROS domain."""
        # a relative folder is below the home folder, where ssh starts
        repo, domain = SshCommand.folder(self._values["pi_repo"]), int(self._values["domain"])
        enter = (
            f"cd {repo} || {{ echo 'no checkout {self._values['pi_repo']} on the Pi'; exit 1; }}"
        )
        return self.command(f"{enter}; export ROS_DOMAIN_ID={domain}; {command}", say)

    def restart_nodes(self, nodes):
        """End these programs: their launch starts them again with the files as they are now."""
        if not all(NODE.fullmatch(node) for node in nodes):
            raise ValueError("not the name of a node")
        ends = "; ".join(f"pkill -INT -f -- '[_]_node:={node}( |$)'" for node in nodes)
        self.command(ends, lambda line: None)
        return ""

    def restart_can(self):
        """Build the CAN files again and restart the CAN system. Returns a problem in words."""
        lines = []
        code = self.script(["restart-can"], lines.append)
        return f"the CAN system did not restart: {' '.join(lines[-2:])}" if code else ""

    def script(self, words, say, arm=True):
        """Run an action of the Pi's rover.sh. The gamepad is on this laptop, never on the Pi."""
        action = " ".join(shlex.quote(w) for w in words)
        return self.in_checkout(
            f'REPO="$PWD" INPUT=none ARM={str(arm).lower()} bash tools/pi/rover.sh {action}', say
        )
