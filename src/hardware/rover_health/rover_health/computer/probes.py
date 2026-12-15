"""What a computer says about itself: temperatures, throttling, load, memory, disk and voltages.

Reads files under /sys and /proc and runs `vcgencmd` where the computer has it. Every value that the
computer does not give is NaN, an empty tuple or None. Plain Python, no ROS.
"""

import math
import re
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path

THERMAL = "sys/class/thermal/thermal_zone*"
HWMON = "sys/class/hwmon/hwmon*"
FIRMWARE_FLAGS = "sys/devices/platform/soc/soc:firmware/get_throttled"
FREQUENCY = "sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq"
THROTTLED_ANSWER = re.compile(r"throttled=(0x[0-9a-fA-F]+)")
PMIC_VOLTAGE = re.compile(r"^\s*(\S+_V)\s+volt\(\d+\)=([-+0-9.eE]+)V", re.MULTILINE)
CORE_VOLTAGE = re.compile(r"volt=([-+0-9.eE]+)V")
MEMORY_LINE = re.compile(r"^(MemTotal|MemAvailable):\s+(\d+)\s*kB", re.MULTILINE)


def number_order(path):
    """A sort key that puts thermal_zone2 before thermal_zone10."""
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", str(path))]


def to_float(text):
    """The number in text, or NaN."""
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


@dataclass(frozen=True)
class ProbeSettings:
    """What the probes need to know, from configs/health/computers.yaml.

    Example:
        >>> ProbeSettings(cpu_pattern="cpu-thermal|coretemp", command_timeout=2.0).command_timeout
        2.0
    """

    cpu_pattern: str  # regular expression; the hottest sensor whose name matches is the CPU
    command_timeout: float  # s a command such as vcgencmd may take before it counts as missing

    def __post_init__(self):
        if not (self.command_timeout > 0.0 and math.isfinite(self.command_timeout)):
            raise ValueError(f"command_timeout must be above zero, got {self.command_timeout}")
        try:
            re.compile(self.cpu_pattern)
        except re.error as error:
            raise ValueError(f"cpu_pattern '{self.cpu_pattern}' is not valid: {error}") from None


@dataclass(frozen=True)
class ThrottleFlags:
    """The four flags of `vcgencmd get_throttled` that matter for the rover.

    Example:
        >>> flags = ThrottleFlags.from_bits(0x50005)
        >>> flags.under_voltage, flags.throttled_since_boot
        (True, True)
    """

    under_voltage: bool  # bit 0, now
    throttled: bool  # bit 2, now
    under_voltage_since_boot: bool  # bit 16
    throttled_since_boot: bool  # bit 18

    @classmethod
    def from_bits(cls, value):
        """The flags in the number that the firmware reports."""
        return cls(
            bool(value & 0x1), bool(value & 0x4), bool(value & 0x10000), bool(value & 0x40000)
        )


@dataclass(frozen=True)
class ComputerSample:
    """One reading of a computer. See rover_msgs/ComputerReadings for the units."""

    cpu_temperature: float
    temperature_names: tuple
    temperatures: tuple
    cpu_frequency: float  # MHz
    load_1m: float
    memory_used: float  # 0 to 1
    disk_used: float  # 0 to 1
    uptime: float  # s
    throttle: object  # ThrottleFlags, or None where the computer has no such flags
    voltage_names: tuple
    voltages: tuple  # V


class ProbeRoot:
    """The place that /sys and /proc are under: "/" on the computer, a folder in a test.

    Example:
        >>> ProbeRoot("/").read("proc/loadavg") is None or True
        True
    """

    def __init__(self, root):
        self._root = Path(root)

    def read(self, relative):
        """The text of a file, without blanks around it, or None when it cannot be read."""
        try:
            return (self._root / relative).read_text(encoding="utf-8", errors="replace").strip()
        except OSError:
            return None

    def folders(self, pattern):
        """The folders that match pattern, in number order."""
        return sorted((p for p in self._root.glob(pattern) if p.is_dir()), key=number_order)

    def disk_used(self):
        """The share of the file system under the root that is used, 0 to 1, or NaN."""
        try:
            usage = shutil.disk_usage(self._root)
        except OSError:
            return math.nan
        return usage.used / usage.total if usage.total else math.nan


class SystemCommand:
    """Runs a command and gives back its text, or None when it is missing, fails or is too slow.

    Example:
        >>> SystemCommand().run(["no_such_command_for_rover_health"], 1.0) is None
        True
    """

    def run(self, args, timeout):
        """The standard output of `args`, a list, within `timeout` s."""
        try:
            done = subprocess.run(
                list(args), capture_output=True, text=True, timeout=timeout, check=False
            )
        except (OSError, subprocess.SubprocessError):
            return None
        return done.stdout if done.returncode == 0 else None


class ComputerProbes:
    """Reads one ComputerSample from the files and commands of a computer.

    Example:
        >>> sample = ComputerProbes(ProbeRoot("/nonexistent"), SystemCommand(),
        ...                         ProbeSettings("cpu", 1.0)).read()
        >>> sample.temperatures
        ()
    """

    def __init__(self, root, command, settings):
        self._root = root
        self._command = command
        self._settings = settings

    def read(self):
        """The ComputerSample of this moment."""
        names, temperatures = self._temperatures()
        pattern = re.compile(self._settings.cpu_pattern)
        cpu = [t for n, t in zip(names, temperatures, strict=True) if pattern.search(n)]
        voltage_names, voltages = self._voltages()
        frequency = to_float(self._root.read(FREQUENCY))
        return ComputerSample(
            cpu_temperature=max(cpu, default=math.nan),
            temperature_names=names,
            temperatures=temperatures,
            cpu_frequency=frequency / 1000.0,
            load_1m=self._first_number("proc/loadavg"),
            memory_used=self._memory_used(),
            disk_used=self._root.disk_used(),
            uptime=self._first_number("proc/uptime"),
            throttle=self._throttle(),
            voltage_names=voltage_names,
            voltages=voltages,
        )

    def _first_number(self, relative):
        words = (self._root.read(relative) or "").split()
        return to_float(words[0]) if words else math.nan

    def _memory_used(self):
        found = {
            key: int(value)
            for key, value in MEMORY_LINE.findall(self._root.read("proc/meminfo") or "")
        }
        if "MemTotal" not in found or "MemAvailable" not in found or found["MemTotal"] == 0:
            return math.nan
        return 1.0 - found["MemAvailable"] / found["MemTotal"]

    def _temperatures(self):
        readings = []
        for zone in self._root.folders(THERMAL):
            name = self._root.read(f"{zone.relative_to(self._root._root)}/type") or zone.name
            readings.append((name, self._root.read(f"{zone.relative_to(self._root._root)}/temp")))
        for hwmon in self._root.folders(HWMON):
            relative = hwmon.relative_to(self._root._root)
            chip = self._root.read(f"{relative}/name") or hwmon.name
            for file in sorted(hwmon.glob("temp*_input"), key=number_order):
                stem = file.name.removesuffix("_input")
                label = self._root.read(f"{relative}/{stem}_label") or stem
                readings.append((f"{chip}_{label}", self._root.read(f"{relative}/{file.name}")))
        good = [(name, to_float(text) / 1000.0) for name, text in readings]
        good = [(name, value) for name, value in good if math.isfinite(value)]
        return tuple(name for name, _ in good), tuple(value for _, value in good)

    def _throttle(self):
        text = self._command.run(["vcgencmd", "get_throttled"], self._settings.command_timeout)
        found = THROTTLED_ANSWER.search(text or "")
        bits = found.group(1) if found else self._root.read(FIRMWARE_FLAGS)
        try:
            return ThrottleFlags.from_bits(int(bits, 16))
        except (TypeError, ValueError):
            return None

    def _voltages(self):
        timeout = self._settings.command_timeout
        pairs = PMIC_VOLTAGE.findall(
            self._command.run(["vcgencmd", "pmic_read_adc"], timeout) or ""
        )
        if not pairs:
            core = CORE_VOLTAGE.search(
                self._command.run(["vcgencmd", "measure_volts", "core"], timeout) or ""
            )
            pairs = [("core", core.group(1))] if core else []
        values = [(name, to_float(text)) for name, text in pairs]
        values = [(name, value) for name, value in values if math.isfinite(value)]
        return tuple(name for name, _ in values), tuple(value for _, value in values)
