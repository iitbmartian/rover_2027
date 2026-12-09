"""Compare two folders of parameter dumps and say what changed."""

import fnmatch
import json
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Difference:
    """One value that is added, removed or changed."""

    kind: str  # added, removed or changed
    target: str
    node: str
    name: str  # "<none>" for a whole node that is missing from one side
    before: object = None
    after: object = None
    origin_before: str = ""
    origin_after: str = ""

    def line(self):
        head = f"{self.kind} {self.target} {self.node} {self.name}"
        if self.kind == "changed":
            moved = f"{self.origin_before} -> {self.origin_after}"
            return f"{head}: {self.before!r} -> {self.after!r}  [{moved}]"
        if self.kind == "removed":
            return f"{head}: {self.before!r}  [{self.origin_before}]"
        return f"{head}: {self.after!r}  [{self.origin_after}]"


@dataclass(frozen=True)
class DumpDiff:
    """The differences of one comparison, in target, node and name order."""

    differences: tuple

    @property
    def empty(self):
        return not self.differences

    def lines(self):
        return [d.line() for d in self.differences]


class DumpComparer:
    """Compares the `<target>.json` files of two folders.

    `ignore` holds fnmatch patterns for expected renames. A pattern is matched against the node
    (`/old_name*`) and against `node:parameter` (`*:use_sim_time`).

    Example:
        >>> diff = DumpComparer(ignore=["/old_node"]).compare("before", "after")
        >>> print("\\n".join(diff.lines()))
    """

    def __init__(self, ignore=()):
        self._ignore = tuple(ignore)

    def compare(self, before, after):
        """DumpDiff of two folders; FileNotFoundError when a folder is missing."""
        old, new = self._read(before), self._read(after)
        found = []
        for target in sorted(set(old) | set(new)):
            found += self._target(target, old.get(target), new.get(target))
        return DumpDiff(tuple(found))

    @staticmethod
    def _read(folder):
        folder = Path(folder)
        if not folder.is_dir():
            raise FileNotFoundError(f"{folder}: not a dump folder")
        return {p.stem: json.loads(p.read_text(encoding="utf-8")) for p in folder.glob("*.json")}

    def _target(self, target, old, new):
        if old is None or new is None:
            side = "added" if old is None else "removed"
            return [Difference(side, target, "<dump file>", "<none>")]
        found = []
        old_nodes, new_nodes = old["nodes"], new["nodes"]
        for node in sorted(set(old_nodes) | set(new_nodes)):
            if self._skipped(node):
                continue
            found += self._node(target, node, old_nodes.get(node), new_nodes.get(node))
        return found

    def _node(self, target, node, old, new):
        old, new = old or {}, new or {}
        old_values, new_values = old.get("parameters", {}), new.get("parameters", {})
        old_from, new_from = old.get("origins", {}), new.get("origins", {})
        found = []
        for name in sorted(set(old_values) | set(new_values)):
            if self._skipped(f"{node}:{name}"):
                continue
            there, here = name in old_values, name in new_values
            kind = "changed" if there and here else "removed" if there else "added"
            if kind == "changed" and old_values[name] == new_values[name]:
                continue
            found.append(
                Difference(
                    kind,
                    target,
                    node,
                    name,
                    old_values.get(name),
                    new_values.get(name),
                    old_from.get(name, "-"),
                    new_from.get(name, "-"),
                )
            )
        return found

    def _skipped(self, text):
        return any(fnmatch.fnmatchcase(text, pattern) for pattern in self._ignore)
