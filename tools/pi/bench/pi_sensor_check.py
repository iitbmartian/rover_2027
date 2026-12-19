"""Asks a wheel board for its sensor check through the Pi, over SSH. No ROS.

The sensor check frame is not in the wheel class of configs/can, so rover_can_bus does not carry it:
the request is sent with cansend on the Pi and the reply read with candump there.
"""

import re
import subprocess
import threading

from bench.wheel_frames import SensorCheck
from connect.ssh_command import SSH_FAILED, SshCommand

LISTEN_SECONDS = 1.5  # candump gives up after this
FRAME = re.compile(r"\b([0-9A-Fa-f]{3})#([0-9A-Fa-f]*)\s*$")


class PiSensorCheck:
    """One sensor check at a time per board, run in a thread so the window keeps going.

    Example:
        PiSensorCheck("<user>@<pi-address>").start(0x063, print)
    """

    def __init__(self, host, bus="can0", run=subprocess.run):
        self.host = host
        self.bus = bus
        self._run = run

    def command(self, can_id):
        """The ssh command line: listen first, then send the request, then wait for the reply."""
        frame = f"{can_id:03X}"
        script = (
            f"(timeout {LISTEN_SECONDS} candump -L -n 2 {self.bus},{frame}:7FF & "
            f"sleep 0.2; cansend {self.bus} {frame}#00; wait)"
        )
        return SshCommand(self.host).run(script)

    @staticmethod
    def parse(output, can_id):
        """The SensorCheck in candump -L lines, or None. Our own 1 byte request is skipped."""
        for line in output.splitlines():
            found = FRAME.search(line.strip())
            if not found or int(found.group(1), 16) != can_id:
                continue
            data = bytes.fromhex(found.group(2))
            if len(data) == 4:
                return SensorCheck.from_bytes(data)
        return None

    def check(self, can_id):
        """Run it and wait: (SensorCheck or None, problem in words or "")."""
        try:
            done = self._run(
                self.command(can_id), capture_output=True, text=True, timeout=10, check=False
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            return None, f"ssh to {self.host} failed: {error}"
        found = self.parse(done.stdout, can_id)
        if found is not None:
            return found, ""
        if done.returncode == SSH_FAILED:
            return None, f"ssh to {self.host} failed: {done.stderr.strip()[:80]}"
        return None, "no reply from the board"

    def start(self, can_id, answer):
        """Run it in a thread; answer(check, problem) is called from that thread."""
        threading.Thread(target=lambda: answer(*self.check(can_id)), daemon=True).start()
