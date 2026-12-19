"""Asks a wheel board for its sensor check through the Pi, over SSH. No ROS.

The sensor check frame is not in the wheel class of configs/can, so rover_can_bus does not carry it:
the request is sent with cansend on the Pi and the reply read with candump there.
"""

import re
import subprocess
import threading
from dataclasses import dataclass

LISTEN_SECONDS = 1.5  # candump gives up after this
FRAME = re.compile(r"\b([0-9A-Fa-f]{3})#([0-9A-Fa-f]*)\s*$")
SENSOR_CHECK_BYTES = 4  # firmware CAN_Send_SensorCheck
MAGNET_DETECTED, MAGNET_TOO_WEAK, MAGNET_TOO_STRONG = 0x20, 0x10, 0x08  # AS5600 STATUS bits
BNO_FUSION_RUNNING = 5  # BNO055 SYS_STATUS


@dataclass(frozen=True)
class SensorCheck:
    """The board's reply to a sensor check: the AS5600 magnet, the BNO055 and the I2C errors.

    Example:
        >>> SensorCheck.from_bytes(bytes([0x20, 5, 1, 0])).problems()
        ()
    """

    magnet_detected: bool
    magnet_too_weak: bool
    magnet_too_strong: bool
    bno_status: int
    bno_ok: bool
    i2c_errors: int  # low byte of the board's count

    @classmethod
    def from_bytes(cls, data):
        """Decode the 4 reply bytes; ValueError for another length."""
        if len(data) != SENSOR_CHECK_BYTES:
            raise ValueError(f"a sensor check reply has 4 bytes, got {len(data)}")
        magnet, bno, bno_ok, errors = data
        return cls(
            magnet_detected=bool(magnet & MAGNET_DETECTED),
            magnet_too_weak=bool(magnet & MAGNET_TOO_WEAK),
            magnet_too_strong=bool(magnet & MAGNET_TOO_STRONG),
            bno_status=bno,
            bno_ok=bool(bno_ok),
            i2c_errors=errors,
        )

    def problems(self):
        """What is wrong, in words; empty when all is well."""
        found = []
        if not self.magnet_detected:
            found.append("no magnet")
        if self.magnet_too_weak:
            found.append("magnet too weak")
        if self.magnet_too_strong:
            found.append("magnet too strong")
        if self.bno_status != BNO_FUSION_RUNNING or not self.bno_ok:
            found.append("IMU not running")
        if self.i2c_errors:
            found.append(f"{self.i2c_errors} I2C errors")
        return tuple(found)


class PiSensorCheck:
    """One sensor check at a time per board, run in a thread so the window keeps going.

    Example:
        PiSensorCheck("freshie2@192.168.69.102").start(0x063, print)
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
        return ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", self.host, script]

    @staticmethod
    def parse(output, can_id):
        """The SensorCheck in candump -L lines, or None. Our own 1 byte request is skipped."""
        for line in output.splitlines():
            found = FRAME.search(line.strip())
            if not found or int(found.group(1), 16) != can_id:
                continue
            data = bytes.fromhex(found.group(2))
            if len(data) == SENSOR_CHECK_BYTES:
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
        if done.returncode == 255:
            return None, f"ssh to {self.host} failed: {done.stderr.strip()[:80]}"
        return None, "no reply from the board"

    def start(self, can_id, answer):
        """Run it in a thread; answer(check, problem) is called from that thread."""
        threading.Thread(target=lambda: answer(*self.check(can_id)), daemon=True).start()
