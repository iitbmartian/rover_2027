"""Wait for a condition instead of sleeping a fixed time."""

import time


def wait_for(condition, timeout=10.0, what="the condition", interval=0.02):
    """Return the first truthy value of condition(), or fail after timeout seconds.

    The failure says what was being waited for, so a hung node reads as a clear message.
    """
    deadline = time.monotonic() + timeout
    while True:
        value = condition()
        if value:
            return value
        if time.monotonic() >= deadline:
            raise AssertionError(f"timed out after {timeout} s waiting for {what}")
        time.sleep(interval)


def settle(seconds):
    """Let the nodes run for a fixed time when there is nothing to wait for (a quiet node)."""
    time.sleep(seconds)
