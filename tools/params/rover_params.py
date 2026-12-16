#!/usr/bin/env python3
"""Send the values of the YAML files to the running nodes, with no restart.

rover params watch    at every save, until Ctrl+C
rover params apply    once, every value that differs
rover params diff     only show what differs
rover params save     write the running values into the files; --dry-run only shows them

It sets the running nodes alone. `rover up` does the same and also copies the file to the Pi.
"""

import argparse
import contextlib
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # tools/, for params

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from params.file_values import FileValues
from params.file_watch import FileWatch
from params.live_params import ABSENT, REFUSED, LiveParams
from params.param_client import ParamClient

REPO = Path(__file__).resolve().parents[2]
LOOK = 0.3  # s between looks at the files
HEAR = 8.0  # s to hear of the running nodes


class ParamsApp:
    """One run of the command."""

    @staticmethod
    def line(change):
        """A Change in words."""
        if not change.node:
            return f"{change.file}: {change.result}: {change.reason}"
        tail = f"  {change.result}" + (f": {change.reason}" if change.reason else "")
        return f"{change.node} {change.name}: {change.old or '-'} -> {change.new or '-'}{tail}"

    def run(self, argv):
        parser = argparse.ArgumentParser(prog="rover params", description=__doc__.split("\n")[0])
        parser.add_argument("action", choices=["watch", "apply", "diff", "save"])
        parser.add_argument("--dry-run", action="store_true", help="save: change no file")
        parser.add_argument(
            "--target", default="real", choices=["real", "gazebo", "unity", "mock", "bench"]
        )
        args = parser.parse_args(argv)
        self._dry_run = args.dry_run
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("rover_params")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spinning = threading.Thread(target=self._spin, args=(executor,), daemon=True)
        spinning.start()
        live = LiveParams(REPO, FileValues(REPO, args.target), FileWatch(REPO), ParamClient(node))
        if live.problem:
            print(f"the files cannot be used: {live.problem}")
            if args.action != "watch":
                return 1
        try:
            if args.action != "watch" and not self._nodes_heard(node, live):
                print("none of the nodes run: start the stack, and check ROS_DOMAIN_ID")
                return 1
            return getattr(self, args.action)(live)
        except KeyboardInterrupt:
            return 0
        finally:
            executor.shutdown()
            spinning.join(2.0)
            node.destroy_node()
            rclpy.try_shutdown()

    @staticmethod
    def _nodes_heard(node, live):
        """Wait until the nodes of the files are known: a program that just started hears of them
        one by one. False when there are none."""
        seen, until = set(), time.monotonic() + HEAR
        while time.monotonic() < until:
            now = set(node.get_node_names()) & set(live.nodes)
            if now and now == seen:
                return True
            seen = now
            time.sleep(1.0)
        return bool(seen)

    @staticmethod
    def _spin(executor):
        with contextlib.suppress(ExternalShutdownException):
            executor.spin()

    def watch(self, live):
        """Until Ctrl+C."""
        print("watching the YAML files, Ctrl+C to stop", flush=True)
        while True:
            changes = live.look()
            for change in changes:
                if change.result != ABSENT:
                    print(self.line(change), flush=True)
            silent = sorted({c.node for c in changes if c.result == ABSENT})
            if silent:
                print(f"not running, nothing sent: {', '.join(silent)}", flush=True)
            time.sleep(LOOK)

    def apply(self, live):
        """1 when a node refused a value."""
        changes = live.apply_all()
        print("\n".join(self.line(c) for c in changes) or "the running nodes have every value")
        return int(any(c.result == REFUSED for c in changes))

    def save(self, live):
        """1 when a value could not be written. Nothing is committed: read git diff."""
        changes = live.save_running(self._dry_run)
        for c in changes:
            print(
                f"{c.file}: {self.line(c)}".replace(
                    "  applied", "  would be written" if self._dry_run else "  written"
                )
            )
        if not changes:
            print("the files have the values of the running nodes")
        return int(any(c.result == REFUSED for c in changes))

    def diff(self, live):
        """Running value -> file value, with the file."""
        found = live.differences()
        for c in found:
            print(f"{c.node} {c.name}: running {c.old}, file {c.new}  ({c.file})")
        silent = live.silent_nodes()
        if silent:
            print(f"not running: {', '.join(silent)}")
        if not found and len(silent) < len(live.nodes):
            print("the running nodes have the values of the files")
        return 0


if __name__ == "__main__":
    sys.exit(ParamsApp().run(sys.argv[1:]))
