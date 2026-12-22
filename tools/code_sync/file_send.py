"""One saved file over the primary computer: the primary's newest version with that file
replaced, so the next rover sync finds the file already in place."""

from dataclasses import asdict, replace
from pathlib import Path

from .device import Order, Row
from .laptop import LaptopStore
from .store import OFFER, StoreError

MODE = "100644"  # a file the primary does not have yet


class FileSend:
    """Sends one file the laptop just saved, and only that file, also while the rover runs, with
    no build. `needed` is the copy that must take it.

    Example:
        >>> send = FileSend(repo, settings, primary, copies, remote, needed="pi")
        >>> send.store(path, before, after)
        ''
    """

    def __init__(self, repo, settings, primary, copies, remote, needed, home=None):
        """primary: {name, checkout}; copies: [{name, target, checkout}]; remote: of the primary."""
        self._settings, self._primary, self._copies = settings, primary, copies
        self._remote, self._needed = remote, needed
        self._store = LaptopStore.of(Path(repo), home)

    def store(self, path, before, after) -> str:
        """Empty when the primary and the needed copy took the file, else why it stayed here."""
        try:
            return self._send(path, before, after)
        except StoreError as error:
            return f"{self._primary['name']}: {error}"

    def _send(self, path, before, after):
        name, head = self._primary["name"], self._remote.head()
        if not head:
            return f"{name} has no version yet: run rover sync"
        self._remote.fetch(self._store)
        if self._text(head, path) != before:
            return f"{name}'s {path} differs from the one the panel changed: run rover sync"
        version = self._version(head, path, after)
        order = Order(version, self._store.number(version), self._settings.never, look=True)
        order = replace(order, force=True, build=False)
        self._remote.send(self._store, version, OFFER)
        rows = self._deliver(order, head)
        problem = self._ready(rows) if rows is not None else f"{name} took another version"
        if problem:
            return problem
        rows = self._deliver(replace(order, look=False), head)
        if rows is None:
            return f"{name} took another version"
        return self._ready(rows, done=True)

    def _text(self, version, path) -> str | None:
        entry = self._store.entries(version).get(path)
        if entry is None:
            return None
        return self._store.contents([entry[1]])[entry[1]].decode("utf-8")

    def _version(self, head, path, after) -> str:
        """The primary's newest version with one file replaced."""
        entries = self._store.entries(head)
        mode = entries.get(path, (MODE, ""))[0]
        blob = self._store.git("hash-object", "-w", "--stdin", data=after.encode()).decode()
        entries[path] = (mode, blob.strip())
        tree = self._store.write(entries)
        return self._store.commit(tree, head, f"panel save of {path}")

    def _deliver(self, order, before):
        """The rows of the primary and its copies; None when its version is another one by now."""
        asked = {**self._primary, "copies": self._copies, "before": before}
        answer = self._remote.far(order.version, {**asked, "order": asdict(order)})
        return None if answer["moved"] else [Row(**row) for row in answer["rows"]]

    def _ready(self, rows, done=False) -> str:
        """Why the file cannot go, "" when it can. A copy that answers takes only this file; the
        needed one answers too. A copy that is off gets it at the next sync."""
        for row in rows:
            essential = row.computer in (self._primary["name"], self._needed)
            if not row.good and (essential or row.state != "no answer"):
                return f"{row.computer}: {row.state}"
            if not done and row.good and (row.own or row.files > 1):
                more = "has files made by hand" if row.own else "is behind"
                return f"{row.computer} {more}: run rover sync"
        return ""
