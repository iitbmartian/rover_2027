"""What the Params screen reads and does, without Textual: the rows, the tree, the edits and the
buttons they allow, and the desk that turns ParamPage's answers (dicts) into frozen views."""

import json
import math
import re
import threading
from dataclasses import dataclass

from params.param_page import CAN, LIVE, PROGRAM, REBUILD

from .snapshot import BAD, OK, WARN

KIND_WORDS = {LIVE: "live", REBUILD: "restart", PROGRAM: "restart", CAN: "CAN restart"}
APPLIED, REFUSED, NOT_COPIED = "applied", "refused", "not copied"  # the results of live_params
NOTHING = "—"


@dataclass(frozen=True)
class ParamRow:
    """One value in one place of one file, with what the rover runs.

    Example:
        ParamRow("a.yaml||kp", "Drive / Wheel loops", "steer.kp", 2.5, "a.yaml", ("wheel_loops",))
    """

    id: str
    place: str
    name: str
    value: object  # in the file
    file: str
    nodes: tuple = ()
    kind: str = LIVE
    comment: str = ""
    running: object = None  # on the rover, None while no node of it runs

    @classmethod
    def from_dict(cls, row):
        return cls(
            row["id"],
            row["place"],
            row["name"],
            row["value"],
            row["file"],
            tuple(row["nodes"]),
            row["kind"],
            row["comment"],
            row["running"],
        )

    @property
    def levels(self) -> tuple:
        """Its place, then the dots of its name but the last."""
        return (*self.place.split(" / "), *self.name.split(".")[:-1])

    @property
    def leaf(self) -> str:
        return self.name.split(".")[-1]

    @property
    def differs(self) -> bool:
        """The rover runs another value than the file has."""
        return self.running is not None and not Edits.same(self.running, self.value)


@dataclass(frozen=True)
class ParamsView:
    """The tree now: every row, or why there are none."""

    problem: str = ""
    waiting: str = ""  # a saved file that the rover does not have yet
    rows: tuple = ()


@dataclass(frozen=True)
class ParamResult:
    """What a button did to one row."""

    id: str
    name: str
    result: str
    reason: str = ""


@dataclass(frozen=True)
class Branch:
    """A branch of the tree. path is the levels joined by "/"."""

    name: str
    path: str
    count: int
    children: tuple = ()


@dataclass(frozen=True)
class BranchLine:
    """A branch as one line of the list: what the screen draws."""

    path: str
    name: str
    depth: int
    count: int
    folded: bool  # shut, and has branches below
    foldable: bool
    edited: bool


@dataclass(frozen=True)
class Buttons:
    """Which buttons the edits allow, the dashboard's rule: live edits enable Apply and Save, an
    edit that needs a restart greys them and enables Apply and restart."""

    live: bool = False
    restart: bool = False
    revert: bool = False
    invalid: str = ""


class ParamTree:
    """The branches of the rows, and the lines of the list for the branches that are open.

    Example:
        >>> ParamTree.lines(rows, open_paths={"Drive"}, path="Drive", edited=set())
    """

    @staticmethod
    def branches(rows) -> tuple:
        top = {}
        for row in rows:
            at, path = top, ""
            for name in row.levels:
                path = f"{path}/{name}" if path else name
                at = at.setdefault(name, [path, 0, {}])
                at[1] += 1
                at = at[2]
        return ParamTree._freeze(top)

    @staticmethod
    def _freeze(level) -> tuple:
        return tuple(
            Branch(name, path, count, ParamTree._freeze(below))
            for name, (path, count, below) in level.items()
        )

    @staticmethod
    def lines(rows, open_paths, edited) -> list:
        """BranchLine for every branch shown; edited: ids of the rows with an edit."""
        marked = {row.id for row in rows} & set(edited)
        out = []

        def walk(branches, depth):
            for branch in branches:
                has = any(row.id in marked and ParamTree.inside(row, branch.path) for row in rows)
                shut = branch.path not in open_paths
                out.append(
                    BranchLine(
                        branch.path,
                        branch.name,
                        depth,
                        branch.count,
                        shut and bool(branch.children),
                        bool(branch.children),
                        has,
                    )
                )
                if not shut:
                    walk(branch.children, depth + 1)

        walk(ParamTree.branches(rows), 0)
        return out

    @staticmethod
    def inside(row, path) -> bool:
        return f"{'/'.join(row.levels)}/".startswith(f"{path}/")

    @staticmethod
    def visible(rows, words, only_changed, only_differs, path, edits) -> list:
        """The rows of a branch, or of a search: every row whose place, name, meaning or nodes
        hold all the words. Searching looks in the whole tree."""
        wanted = words.lower().split()
        searching = bool(wanted) or only_changed or only_differs
        out = []
        for row in rows:
            if only_changed and not edits.get(row.id):
                continue
            if only_differs and not row.differs:
                continue
            text = f"{row.place} {row.name} {row.comment} {' '.join(row.nodes)}".lower()
            if all(word in text for word in wanted) and (searching or ParamTree.inside(row, path)):
                out.append(row)
        return out


@dataclass(frozen=True)
class Edit:
    """What is typed for a row, and what the file had when the edit began."""

    text: str
    base: object


class Edits:
    """The edits waiting, one per row, as the dashboard's Edits.

    Example:
        edits = Edits()
        edits.set(row, "3.0")
        edits.buttons(rows)   # Buttons(live=True, ...)
    """

    def __init__(self):
        self._edits = {}

    @staticmethod
    def same(a, b) -> bool:
        return json.dumps(a, sort_keys=True) == json.dumps(b, sort_keys=True)

    @property
    def ids(self) -> list:
        return list(self._edits)

    def __len__(self):
        return len(self._edits)

    def get(self, row_id):
        return self._edits.get(row_id)

    def set(self, row, text):
        """A field was changed. Back at the value of the file it is no edit any more."""
        old = self._edits.get(row.id)
        base = old.base if old else row.value
        try:
            back = self.same(self.parse(row, text), row.value)
        except ValueError:
            back = False  # not finished typing: it stays an edit and cannot be sent
        if back:
            self._edits.pop(row.id, None)
        else:
            self._edits[row.id] = Edit(text, base)

    def drop(self, row_id):
        self._edits.pop(row_id, None)

    def clear(self):
        self._edits.clear()

    def conflict(self, row) -> bool:
        """The file got another value while the field was being edited."""
        edit = self._edits.get(row.id)
        return edit is not None and not self.same(edit.base, row.value)

    def tidy(self, rows):
        """Rows that are gone, or that the file now has as edited, are no edits any more."""
        by_id = {row.id: row for row in rows}
        for row_id in self.ids:
            row = by_id.get(row_id)
            if row is None:
                self.drop(row_id)
            else:
                self.set(row, self._edits[row_id].text)

    @staticmethod
    def parse(row, text):
        """The text as the type that the file has; ValueError names the value."""
        words = text.strip()
        if isinstance(row.value, str) or row.value is None:
            return words
        kind = Edits._kind(row.value)
        if isinstance(row.value, bool):
            if words not in ("true", "false"):
                raise ValueError(f"{row.name}: '{words}' is not {kind}")
            return words == "true"
        try:
            value = json.loads(
                Edits._number(words) if isinstance(row.value, int | float) else words
            )
        except ValueError:
            raise ValueError(f"{row.name}: '{words}' is not {kind}") from None
        wrong = isinstance(value, bool) or isinstance(value, list) != isinstance(row.value, list)
        if wrong or (not isinstance(value, list) and not isinstance(value, int | float)):
            raise ValueError(f"{row.name}: '{words}' is not {kind}")
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError(f"{row.name}: '{words}' is not {kind}")
        return value

    @staticmethod
    def _number(words):
        words = re.sub(r"^\+", "", words)
        words = re.sub(r"^(-?)\.", r"\g<1>0.", words)
        return re.sub(r"\.$", "", words)

    @staticmethod
    def _kind(value):
        if isinstance(value, bool):
            return "true or false"
        return "a list such as [1, 2]" if isinstance(value, list) else "a number"

    def changes(self, rows) -> list:
        """What to send, [{"id", "value"}]; ValueError for the first value that cannot be."""
        by_id = {row.id: row for row in rows}
        return [
            {"id": row_id, "value": self.parse(by_id[row_id], self._edits[row_id].text)}
            for row_id in self.ids
            if row_id in by_id
        ]

    def buttons(self, rows) -> Buttons:
        if not self._edits:
            return Buttons()
        invalid = ""
        try:
            self.changes(rows)
        except ValueError as error:
            invalid = str(error)
        by_id = {row.id: row for row in rows}
        restart = any(by_id[i].kind != LIVE for i in self.ids if i in by_id)
        return Buttons(not restart and not invalid, restart and not invalid, True, invalid)


KINDS = {REFUSED: BAD, NOT_COPIED: WARN}  # of the event of a result; any other is fine


class ParamWords:
    """The words of the screen."""

    @staticmethod
    def show(value) -> str:
        if value is None:
            return NOTHING
        return value if isinstance(value, str) else json.dumps(value)

    @staticmethod
    def restart(rows) -> str:
        """The question before a restart: what restarts, and what it does."""
        nodes = sorted({n for r in rows if r.kind != LIVE for n in r.nodes})
        lines = [f"Apply and restart. Restarts: {', '.join(nodes) or 'nothing'}."]
        programs = sorted({n for r in rows if r.kind == PROGRAM for n in r.nodes})
        if programs:
            lines.append(
                f"These programs restart and do nothing for a few seconds: {', '.join(programs)}."
            )
        parts = sorted({n for r in rows if r.kind == REBUILD for n in r.nodes})
        if parts:
            lines.append(
                f"{', '.join(parts)}: the motors stop, and move again after the sticks were let go."
            )
        if any(r.kind == CAN for r in rows):
            lines.append("The whole CAN system restarts: no board answers for about 15 seconds.")
            if any(r.kind == CAN and r.file.endswith("boards.yaml") for r in rows):
                lines.append(
                    "Values of a wheel board are built into its firmware: after this change the "
                    "board is refused until it is flashed."
                )
        if "brake" in programs:
            lines.append("The brake node starts RELEASED.")
        lines += ["Nothing brakes by itself. Stop the rover first.", "Save the values and restart?"]
        return "\n\n".join(lines)

    @staticmethod
    def result(result) -> str:
        if result.reason:
            return result.reason
        return {APPLIED: "applied", "not running": "not running"}.get(result.result, result.result)

    @staticmethod
    def summary(results) -> str:
        """One line for what a button did."""
        if not results:
            return ""
        bad = [r for r in results if r.result == REFUSED]
        if bad:
            return f"refused {bad[0].name}: {bad[0].reason}" + (
                f" (and {len(bad) - 1} more)" if len(bad) > 1 else ""
            )
        here = [r for r in results if r.result == NOT_COPIED]
        if here:
            return f"{len(here)} not on the rover: {here[0].reason}"
        return f"{len(results)} done: " + ", ".join(sorted({r.result for r in results}))


class ParamsDesk:
    """Between the hub and a page (the real ParamPage, or FakeParamPage): turns its dicts into
    frozen views, says every result in the events, and refuses with ValueError.

    Example:
        desk = ParamsDesk(page, events)
        desk.save([{"id": row_id, "value": 3.0}])
    """

    def __init__(self, page, events):
        self._page, self._events = page, events

    def view(self) -> ParamsView:
        found = self._page.view()
        rows = tuple(ParamRow.from_dict(r) for r in found["rows"])
        return ParamsView(found["problem"], found["waiting"], rows)

    def apply(self, changes):
        return self._do("apply", self._page.apply, changes)

    def save(self, changes):
        return self._do("save", self._page.save, changes)

    def restart(self, changes):
        return self._do("apply and restart", self._page.restart, changes)

    def _do(self, what, call, changes):
        try:
            results = tuple(ParamResult(**r) for r in call(changes))
        except ValueError as error:
            self._events.add(f"params {what}: {error}", WARN)
            raise
        for r in results:
            words = f"{r.name}: {ParamWords.result(r)}"
            self._events.add(f"params {what}: {words}", KINDS.get(r.result, OK))
        return results


class Worker:
    """Runs one call at a time in a thread, so that a slow rover never stops the screen.
    start(call) returns False while one runs; take() gives the finished (value, error) once.

    Example:
        worker = Worker()
        worker.start(lambda: hub.params_view())
        worker.take()   # None until done, then (view, None) or (None, "why")
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._running, self._done = False, None

    @property
    def busy(self) -> bool:
        return self._running

    def start(self, call) -> bool:
        with self._lock:
            if self._running:
                return False
            self._running, self._done = True, None
        threading.Thread(target=self._run, args=(call,), daemon=True).start()
        return True

    def _run(self, call):
        try:
            done = (call(), None)
        except Exception as error:  # the rover may fail in any way: it is said, not raised
            done = (None, str(error) or type(error).__name__)
        with self._lock:
            self._running, self._done = False, done

    def take(self):
        with self._lock:
            done, self._done = self._done, None
        return done
