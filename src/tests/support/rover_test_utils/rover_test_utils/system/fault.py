"""Break a running system on purpose: kill or freeze a node, silence a commander."""

import os
import signal
from pathlib import Path


class FaultInjector:
    """Signals to the processes of one launched stack, found by their node name."""

    def __init__(self, stack, proc=Path("/proc")):
        self._stack = stack
        self._proc = proc
        self._frozen = []

    def _pids(self, node):
        wanted = f"__node:={node}".encode()
        found = []
        for entry in self._proc.glob("[0-9]*"):
            try:
                words = (entry / "cmdline").read_bytes().split(b"\0")
                if wanted in words and os.getpgid(int(entry.name)) in self._stack.groups:
                    found.append(int(entry.name))
            except (OSError, ProcessLookupError):
                continue  # it ended while we looked
        if not found:
            raise AssertionError(f"no process of node {node} in the launched stack")
        return found

    def _signal(self, node, sig):
        pids = self._pids(node)
        for pid in pids:
            os.kill(pid, sig)
        return pids

    def kill(self, node):
        self._signal(node, signal.SIGKILL)

    def freeze(self, node):
        """The process stays but does nothing, as a hung node. thaw() before the stack stops."""
        self._frozen += self._signal(node, signal.SIGSTOP)

    def thaw(self):
        for pid in self._frozen:
            os.kill(pid, signal.SIGCONT)
        self._frozen = []


class Commander:
    """Publishes one message steadily through an observer node until silenced."""

    def __init__(self, node, msg_type, topic, message, rate):
        publisher = node.create_publisher(msg_type, topic, 10)
        self._timer = node.create_timer(1.0 / rate, lambda: publisher.publish(message))

    def silence(self):
        self._timer.cancel()
