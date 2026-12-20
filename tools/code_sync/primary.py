"""The primary computer: it makes the next version, takes it, and hands it to the copies."""

import fcntl
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import asdict

from .device import Row
from .remote import NoAnswer, Remote
from .store import HEAD, OFFER, StoreError


class Primary:
    """Runs on the primary computer.

    Example:
        >>> Primary(Device("nuc", "~/rover_2027"), [{"name": "pi", "target": "<user>@<address>",
        ...     "checkout": "~/rover_2027"}]).deliver(order, before)
        {'moved': False, 'rows': [...]}
    """

    def __init__(self, device, copies, remote=Remote):
        self._device, self._copies, self._remote = device, copies, remote

    def deliver(self, order, before) -> dict:
        """before: the version the laptop started from. Another one by now: nothing is done."""
        with self._alone():
            store = self._device.store
            if store.read(HEAD) != before:
                return {"moved": True, "rows": []}
            if not order.look and order.version != before:
                store.point(HEAD, order.version, before)
            # every computer builds for itself, so they work at the same time
            with ThreadPoolExecutor(1 + len(self._copies)) as pool:
                own = pool.submit(row_of, self._device.name, self._device.take, order)
                others = [
                    pool.submit(row_of, c["name"], self._copy, c, order) for c in self._copies
                ]
                rows = [work.result() for work in [own, *others]]
        return {"moved": False, "rows": [asdict(row) for row in rows]}

    @contextmanager
    def _alone(self):
        """One sync at a time; a second one waits here for the first."""
        with open(self._device.home / ".rover" / "code.lock", "w", encoding="utf-8") as file:
            fcntl.flock(file, fcntl.LOCK_EX)
            yield

    def _copy(self, copy, order) -> Row:
        if not copy["target"]:
            return Row(copy["name"], "no address yet")
        key = self._device.home / ".ssh" / "rover_ed25519"
        there = self._remote(copy["target"], key=str(key) if key.is_file() else "")
        there.head()
        there.send(self._device.store, order.version, OFFER if order.look else HEAD)
        answer = there.far(
            order.version,
            {"name": copy["name"], "checkout": copy["checkout"], "order": asdict(order)},
        )
        return Row(**answer["rows"][0])


def row_of(name, work, *values) -> Row:
    """The row of one computer: one that fails leaves the others to finish."""
    try:
        return work(*values)
    except NoAnswer:
        return Row(name, "no answer", good=False)
    except (StoreError, OSError) as error:
        return Row(name, str(error), good=False)
