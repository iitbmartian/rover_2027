"""Sends what a save changed to the running nodes and remembers every answer. No ROS."""

import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, replace

from params.file_values import FilesError, FileValues
from params.yaml_edit import EditError, YamlEdit

APPLIED, REFUSED, RESTART, ABSENT, NOTE = "applied", "refused", "restart", "not running", "note"
RETRY = 10.0  # s between two tries to copy a file to a rover that did not take it
NOT_COPIED = "not copied"  # saved on this computer, and the rover still has the old file


@dataclass(frozen=True)
class Change:
    """One line of the live screen.

    Example:
        Change(3, 1700000000.0, "loops.yaml", "wheel_controller", "steer.kp", "2.5", "3.0", APPLIED)
    """

    save: int  # number of the save it came with
    at: float  # s, wall clock
    file: str
    node: str = ""
    name: str = ""
    old: str = ""
    new: str = ""
    result: str = NOTE
    reason: str = ""


@dataclass(frozen=True)
class Answer:
    """What a node said to a set of values.

    Example:
        Answer(REFUSED, "steer.kp: -1.0 is below the smallest value 0.0")
    """

    result: str
    reason: str = ""


class LiveParams:
    """Follows the files of one target.

    files: FileValues. watch: FileWatch. nodes.send(node, {name: value}) gives
    {name: Answer} and leaves out the names the node does not have; nodes.read(node, names) gives
    {name: value}, or None when the node does not run. keep(path, before, after) stores an accepted
    file on the rover, which should still hold `before`, and returns a problem in words, "" when it
    is stored.

    Example:
        live = LiveParams(files, watch, nodes, keep)
        live.look()    # often: applies what was saved since
        live.undo(3)   # the file goes back to the text before save 3
    """

    def __init__(self, repo, files, watch, nodes, keep=None, clock=time.time):
        self._repo, self._files, self._watch = repo, files, watch
        self._nodes, self._clock = nodes, clock
        self.to_rover = keep is not None  # a save also goes to the rover
        self._keep = keep or (lambda path, before, after: "")
        self._lock = threading.RLock()
        self._changes = deque(maxlen=200)
        self._saves = {}  # number -> [Save]
        self._rover_has = {}  # path -> the text the rover holds, once it was saved here
        self._count = 0
        self.uncopied = {}  # path -> why the rover does not have the newest save of it
        self._tried = clock()
        self.problem = ""  # why the files cannot be used now, "" when they can
        self._values = self._read() or {}
        self._show()

    def _read(self):
        """The new values of the files, None when they cannot be used."""
        try:
            values = self._files.read()
        except FilesError as error:
            self.problem = str(error)
            return None
        self.problem = ""
        return values

    # -- a save --------------------------------------------------------------------------------
    def look(self, restarts=False):
        """Apply the files saved since the last look. Returns the new Changes. restarts: what
        reads them starts again next, so files that no node takes live go to the rover too."""
        with self._lock:
            saves = self._watch.saves()
            if not saves:
                return []
            for save in saves:
                self._rover_has.setdefault(save.path, save.before)
            before, after = self._values, self._read()
            new = []
            self._count += 1
            number = self._count
            if after is None:
                # the last good values stay the base, so the next good save sends all that differs
                new = [self._note(number, s.path, REFUSED, self.problem) for s in saves]
            else:
                if not before:  # the files were broken at the start: nothing is known to differ
                    before = after
                new = self._send(number, before, after)
                self._values = after
                new += self._store(number, saves, new, restarts)
            self._changes.extend(new)
            self._show()
            return new

    def _note(self, number, path, result, reason):
        return Change(number, self._clock(), path, result=result, reason=reason)

    def _send(self, number, before, after):
        new = []
        for node, values in after.items():
            old = before.get(node, {})
            changed = {k: v for k, v in values.items() if k not in old or old[k].value != v.value}
            if changed:
                new += self._set(number, node, changed, old)
            for name in sorted(set(old) - set(values)):
                new.append(
                    Change(
                        number, self._clock(), old[name].origin, node, name,
                        self._text(old[name].value), "", RESTART,
                        "removed from the files: the node keeps it until it restarts",
                    )
                )  # fmt: skip
        return new

    def _set(self, number, node, changed, old):
        answers = self._nodes.send(node, {k: v.value for k, v in changed.items()})
        return [
            Change(
                number, self._clock(), changed[name].origin, node, name,
                self._text(old[name].value) if name in old else "",
                self._text(changed[name].value), answer.result, answer.reason,
            )
            for name, answer in answers.items()
        ]  # fmt: skip

    def _store(self, number, saves, changes, restarts):
        """Copy the saved files to the rover, but none that a node refused."""
        notes = []
        for save in saves:
            needs = FileValues.not_live(save.path)
            if needs and not restarts:
                notes.append(self._note(number, save.path, RESTART, f"not sent: {needs}"))
                continue
            self._saves[number] = [*self._saves.get(number, []), save]
            mine = [c for c in changes if c.file == save.path]
            if any(c.result == REFUSED for c in mine):
                notes.append(self._note(number, save.path, NOTE, "not copied to the rover"))
                continue
            problem = self._keep(save.path, self._rover_has[save.path], save.after)
            if not problem:
                self._rover_has[save.path] = save.after
                self.uncopied.pop(save.path, None)
            if problem:
                self.uncopied[save.path] = problem
                notes.append(self._note(number, save.path, NOTE, problem))
            elif not mine:
                notes.append(
                    self._note(
                        number, save.path, NOTE, "no running value changed: a later file may set it"
                    )
                )
        return notes

    @property
    def waiting(self):
        """What the rover does not have yet, in words, "" when it has every save."""
        with self._lock:
            if not self.uncopied:
                return ""
            path, why = next(iter(self.uncopied.items()))
            more = f" and {len(self.uncopied) - 1} more" if len(self.uncopied) > 1 else ""
            return f"not on the rover yet, tried again: {path}{more} ({why})"

    def copy_again(self):
        """Try the copies that did not reach the rover once more, not more often than RETRY."""
        with self._lock:
            if not self.uncopied or self._clock() - self._tried < RETRY:
                return
            for path in list(self.uncopied):
                after = (self._repo / path).read_text(encoding="utf-8")
                problem = self._keep(path, self._rover_has[path], after)
                if problem:
                    self.uncopied[path] = problem
                else:
                    self._rover_has[path] = after
                    del self.uncopied[path]
            self._tried = self._clock()  # after the wait for an answer

    @staticmethod
    def _text(value):
        return str(value).lower() if isinstance(value, bool) else str(value)

    # -- asked by a person -----------------------------------------------------------------------
    def undo(self, number):
        """Put the files of a save back as they were before it. ValueError when one was saved
        again since: its newer text would be lost."""
        with self._lock:
            saves = self._saves.get(number)
            if not saves:
                raise ValueError("this save cannot be undone")
            for save in saves:
                if (self._repo / save.path).read_text(encoding="utf-8") != save.after:
                    raise ValueError(f"{save.path} was changed again since, undo that first")
            for save in saves:
                (self._repo / save.path).write_text(save.before, encoding="utf-8")
            del self._saves[number]
            return self.look()

    @property
    def files(self):
        """The FileValues that this follows."""
        return self._files

    @property
    def nodes(self):
        """The names of the nodes that the files speak of."""
        return tuple(self._values)

    def silent_nodes(self):
        """The nodes of the files that do not run."""
        with self._lock:
            return [n for n, v in self._values.items() if self._nodes.read(n, list(v)) is None]

    def differences(self):
        """Where a running node and the files disagree: [Change], old the running value."""
        with self._lock:
            found = []
            for node, values in self._values.items():
                running = self._nodes.read(node, list(values))
                for name, value in sorted((running or {}).items()):
                    wanted = values[name]
                    if value != wanted.value:
                        found.append(
                            Change(
                                0, self._clock(), wanted.origin, node, name,
                                self._text(value), self._text(wanted.value),
                            )
                        )  # fmt: skip
            return found

    def apply_all(self):
        """Send every file value that a running node does not have."""
        with self._lock:
            self._count += 1
            new = []
            for node in sorted({d.node for d in self.differences()}):
                running = self._nodes.read(node, list(self._values[node])) or {}
                wanted = {
                    k: v
                    for k, v in self._values[node].items()
                    if k in running and running[k] != v.value
                }
                old = {k: type(v)(running[k], v.origin) for k, v in wanted.items()}
                new += self._set(self._count, node, wanted, old)
            self._changes.extend(new)
            self._show()
            return new

    def save_running(self, dry_run=False):
        """Write every running value that differs into the file that decides it: [Change], old the
        file's value. Nothing is sent: the nodes have these values."""
        with self._lock:
            done, texts = [], {}
            for d in self.differences():
                path = self._repo / d.file
                running = self._nodes.read(d.node, [d.name])[d.name]
                result, reason = APPLIED, ""
                try:
                    if not path.is_file():
                        raise EditError("set by the launch, not by a file")
                    text = texts.get(path) or path.read_text(encoding="utf-8")
                    texts[path] = YamlEdit.replace(text, d.node, d.name, running)
                except EditError as error:
                    result, reason = REFUSED, str(error)
                done.append(replace(d, old=d.new, new=d.old, result=result, reason=reason))
            if not dry_run:
                for path, text in texts.items():
                    path.write_text(text, encoding="utf-8")
            return done

    def _show(self):
        self._view = {
            "problem": self.problem,
            "undoable": sorted(self._saves, reverse=True)[:20],
            "changes": [asdict(c) for c in reversed(self._changes)][:60],
        }

    def view(self):
        """What the page shows, newest first. Never waits for a change that is being sent."""
        return self._view
