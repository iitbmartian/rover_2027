"""The MCP2515 of a Pi as the kernel shows it: interrupts, the irq thread and the log."""

from rover_can_supervisor.status.readings import Report, worst

PERMISSION = "dmesg needs permission: sudo sysctl kernel.dmesg_restrict=0"


class ControllerCollector:
    """Reads /proc/interrupts, `ps` and, when kernel_log is on, `dmesg` for one CAN interface.

    A rising interrupt count shows the chip talks; a flat one while boards are silent means the chip
    is silent too (wiring, crystal or interrupt pin). The irq thread priority is compared with the
    driver's irq_priority. Everything is n/a, not a problem, on a machine without an MCP2515.

    Args:
        interface: the kernel's name of the interface, for log lines.
        files: reads /proc/interrupts.
        runner: runs ps and dmesg.
        irq_priority: configs/can/driver.yaml irq_priority, 0 leaves the thread alone.
        flat_after: s of a flat count, while boards are silent, that is a warning.
        kernel_log: read the kernel log (off by default, it can need permission).
        log_lines: newest CAN lines of the log to show.
        log_window: s of the log to read.
        command_limit: s a program (ps, dmesg) may run.

    Example:
        collector = ControllerCollector(
            "drive", DiskFiles(), CommandRunner(), irq_priority=85, flat_after=5.0,
            kernel_log=False, log_lines=5, log_window=60.0,
            command_limit=3.0)
        report = collector.collect(now=12.0, expecting_traffic=True)
    """

    def __init__(
        self,
        interface,
        files,
        runner,
        irq_priority,
        flat_after,
        kernel_log,
        log_lines,
        log_window,
        command_limit,
    ):
        self._interface = interface
        self._files = files
        self._runner = runner
        self._irq_priority = irq_priority
        self._flat_after = flat_after
        self._kernel_log = kernel_log
        self._log_lines = log_lines
        self._log_window = log_window
        self._command_limit = command_limit
        self._count = None
        self._count_time = None
        self._moved_at = None

    def collect(self, now, expecting_traffic):
        """The Report now; expecting_traffic is true while a board is lost or unhealthy."""
        values, problems = {}, []
        values.update(self._interrupts(now, expecting_traffic, problems))
        values.update(self._priority(problems))
        if self._kernel_log:
            values["ctrl_kernel_log"] = self._log()
        return Report(
            worst(level for level, _ in problems), "; ".join(text for _, text in problems), values
        )

    def _interrupts(self, now, expecting_traffic, problems):
        try:
            text = self._files.read("/proc/interrupts")
        except FileNotFoundError:
            return {"ctrl_interrupts": "n/a (no /proc/interrupts on this machine)"}
        counts = [self._sum(line) for line in text.splitlines() if "mcp251x" in line]
        if not counts:
            return {"ctrl_interrupts": "n/a (no mcp251x line in /proc/interrupts: no MCP2515 here)"}
        count = sum(counts)
        values = {"ctrl_interrupts": str(count)}
        if self._count is not None and now > self._count_time:
            rate = (count - self._count) / (now - self._count_time)
            values["ctrl_interrupt_rate"] = f"{rate:.1f}"
        if self._count is None or count != self._count:
            self._moved_at = now
        self._count, self._count_time = count, now
        flat = now - self._moved_at
        if expecting_traffic and flat >= self._flat_after:
            problems.append(
                (
                    "warn",
                    f"no mcp251x interrupt for {flat:.0f} s while boards are silent: "
                    "check the wiring, the crystal and the interrupt pin",
                )
            )
        return values

    @staticmethod
    def _sum(line):
        """The interrupt counts of one /proc/interrupts line, summed over the CPUs."""
        total = 0
        for word in line.split()[1:]:
            if not word.isdigit():
                break
            total += int(word)
        return total

    def _priority(self, problems):
        try:
            code, text = self._runner.run(
                ["ps", "-eo", "pid,cls,rtprio,comm"], self._command_limit
            )
        except (FileNotFoundError, TimeoutError):
            return {"ctrl_irq_priority": "n/a (ps is not installed)"}
        found = [line.split() for line in text.splitlines() if "irq/" in line and "mcp251x" in line]
        if code != 0 or not found:
            return {"ctrl_irq_priority": "n/a (no irq thread of the mcp251x)"}
        priority = found[0][2]
        if self._irq_priority and priority != str(self._irq_priority):
            problems.append(
                (
                    "warn",
                    f"irq thread priority is {priority}, configs say {self._irq_priority}: "
                    "activate the driver, it sets it",
                )
            )
        return {"ctrl_irq_priority": priority}

    def _log(self):
        try:
            code, text = self._runner.run(
                ["dmesg", "--since", f"-{self._log_window:.0f} seconds"], self._command_limit
            )
        except (FileNotFoundError, TimeoutError):
            return "n/a (dmesg is not available)"
        if code != 0:
            return f"n/a ({PERMISSION})" if "not permitted" in text else f"n/a ({text.strip()})"
        wanted = ("mcp251x", self._interface)
        lines = [line for line in text.splitlines() if any(word in line for word in wanted)]
        return " | ".join(lines[-self._log_lines :]) or "none"
