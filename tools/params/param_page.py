"""The Parameters page of the dashboard: every value of the YAML files in one tree, and the three
things a person can do with a changed one: apply, save, apply and restart. No ROS."""

import importlib
import math
import threading
import time
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import yaml

from params.file_values import FilesError
from params.file_watch import PLACES
from params.live_params import ABSENT, APPLIED, NOT_COPIED, REFUSED
from params.yaml_edit import EditError, YamlEdit

LIVE, REBUILD, PROGRAM, CAN = "live", "rebuild", "program", "can"
KINDS = {"live": LIVE, "restart": REBUILD}  # of a ParameterTable -> here; any other: PROGRAM
WORST = (LIVE, REBUILD, PROGRAM, CAN)
CONFIG = Path(__file__).with_name("page.yaml")
BY_LAUNCH = "set by the launch"
MORE = "More files"  # the branch of the files that no rule of page.yaml places
PATIENCE = 1.0  # s that a view waits for the nodes; a later one shows what came after it
NEXT_START = "counts from the next start of what reads it"


@dataclass
class Row:
    """One value in one place of one file.

    Example:
        Row("a.yaml|loops|kp", "Drive / Wheel loops", "kp", 2.5, "a.yaml", ["loops"])
    """

    id: str
    place: str  # the branch of the tree
    name: str
    value: object  # in the file
    file: str
    nodes: list = field(default_factory=list)  # that use it
    kind: str = LIVE
    comment: str = ""
    running: object = None  # on the rover, None while no node of it runs
    path: tuple = ()  # of keys, for a file that is read as it is and not through a node
    known: bool = False  # a node with a table uses it


class Tables:
    """The ParameterTable of each node, from the code of the node itself.

    Example:
        Tables({"wheel_controller": "package.module:TableClass"}).kind("wheel_controller", "remote")
    """

    def __init__(self, classes):
        self._classes, self._tables = classes, {}

    def table(self, node):
        """The table, None for a node without one or without a build on this laptop."""
        if node not in self._tables:
            module, _, name = self._classes.get(node, "").partition(":")
            try:
                found = getattr(importlib.import_module(module), name).build() if module else None
            except ImportError:
                found = None
            self._tables[node] = found
        return self._tables[node]

    def kind(self, node, name):
        """How the node takes a change; PROGRAM when nothing says otherwise. None when the node has
        no use for the value: a shared file holds values of others too."""
        table = self.table(node)
        if table is None:
            return PROGRAM
        return KINDS.get(table.rows[name][0], PROGRAM) if name in table.rows else None

    def refusal(self, node, name, value):
        """Why the node would refuse a value that it takes while it runs, "" when it would not."""
        table = self.table(node)
        if table is None or name not in table.rows or table.rows[name][0] not in KINDS:
            return ""
        return table.rows[name][1](value)


class ParamPage:
    """Reads the tree and carries out the buttons.

    live: LiveParams, which sends, copies to the rover and remembers. files: its FileValues.
    nodes: ParamClient. restart(nodes) ends those programs so that they start again, and
    restart_can() the CAN system; both return a problem in words, "" when done.

    Example:
        page = ParamPage(repo, live, files, client, restart, restart_can)
        page.save([{"id": row_id, "value": 3.0}])
    """

    def __init__(self, repo, live, files, nodes, restart, restart_can, config=None):
        self._repo, self._live, self._files, self._nodes = Path(repo), live, files, nodes
        self._restart, self._restart_can = restart, restart_can
        config = config or yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
        self._places, self._can = config["places"], config["can_files"]
        self._tables = Tables(config["tables"])
        self._lock = threading.RLock()
        self._kept, self._stamp = None, None  # the rows, and the files they are from
        self._asking, self._told = {}, {}  # node -> the thread that reads it, its last answer

    # -- the tree --------------------------------------------------------------------------------
    def view(self):
        """{"problem", "waiting", "rows"}: every row with its value on the rover. waiting: which
        saved file the rover does not have yet; each view tries again. A slow network holds back
        the values on the rover alone: the files are shown at once."""
        with self._lock:
            try:
                rows = self.rows()
            except FilesError as error:
                return {"problem": str(error), "waiting": "", "rows": []}
            self._live.copy_again()
            self._add_running(rows.values())
            shown = [{**asdict(r), "running": self._plain(r.running)} for r in rows.values()]
            return {"problem": "", "waiting": self._live.waiting, "rows": shown}

    def rows(self):
        """{id: Row}, without the values on the rover. Read again only when a file changed."""
        stamp = self._stamp_of_files()
        if self._kept is None or stamp != self._stamp:
            self._kept, self._stamp = self._read_rows(), stamp
        return {key: replace(row, running=None) for key, row in self._kept.items()}

    def _paths(self):
        """Every YAML file of the places that a save is noticed in."""
        return sorted(
            {p for place in PLACES for d in self._repo.glob(place) for p in d.rglob("*.yaml")}
        )

    def _stamp_of_files(self):
        return tuple((str(p), p.stat().st_mtime_ns, p.stat().st_size) for p in self._paths())

    def _read_rows(self):
        values, texts, rows = self._files.read(), {}, {}

        def text(file):
            if file not in texts:
                texts[file] = (self._repo / file).read_text(encoding="utf-8")
            return texts[file]

        for node, parameters in values.items():
            for name, found in parameters.items():
                if not (self._repo / found.origin).is_file():
                    continue  # set by the launch: there is no place to change it
                kind = self._tables.kind(node, name)
                if kind is None:
                    continue
                known = self._tables.table(node) is not None
                block, comment = YamlEdit.describe(text(found.origin), node, name) or ("", "")
                row_id = f"{found.origin}|{block}|{name}"
                row = rows.get(row_id)
                if row is None:
                    place = self._place(node, found.origin)
                    comment = comment or self._comment_below(node, name, found.origin, text)
                    row = rows[row_id] = Row(
                        row_id, place, name, found.value, found.origin, kind=kind, comment=comment
                    )
                # nodes that only load a shared file, such as the limits, have no say in its values
                # as soon as a node that is known to use them has
                if known and not row.known:
                    row.nodes, row.kind, row.known = [], LIVE, True
                if known == row.known:
                    row.nodes.append(node)
                    row.kind = max(row.kind, kind, key=WORST.index)
        for file, place in self._can.items():
            for path, value, comment in YamlEdit.leaves(text(file)):
                name = ".".join(path)
                row_id = f"{file}||{name}"
                rows[row_id] = Row(
                    row_id, place, name, value, file, ["CAN system"], CAN, comment, path=path
                )
        rows.update(self._more_rows({row.file for row in rows.values()}, text))
        return rows

    def _more_rows(self, shown, text):
        """The values of the files that are not shown yet. Nothing here knows who reads them."""
        rows = {}
        for found in self._paths():
            file = found.relative_to(self._repo).as_posix()
            if file in shown or file.startswith("src/tests/"):
                continue
            levels = [p for p in Path(file).with_suffix("").parts if p not in ("configs", "config")]
            place = " / ".join([MORE, *(levels[2:] if levels[0] == "src" else levels)])
            for path, value, comment in YamlEdit.leaves(text(file)):
                name = ".".join(key for key in path if key != "ros__parameters")
                row_id = f"{file}||{name}"
                rows[row_id] = Row(
                    row_id, place, name, value, file, kind=PROGRAM, comment=comment, path=path
                )
        return rows

    def _place(self, node, file):
        for rule in self._places:
            if rule.get("file", file) == file and rule.get("node", node) == node:
                return rule["place"]
        return f"Other / {node}"

    def _comment_below(self, node, name, file, text):
        """A file of one target often changes a value without saying again what it means: the
        comment of the file below it does."""
        files = self._files.files.get(node, [])
        for other in reversed(files[: files.index(file)] if file in files else []):
            if (self._repo / other).is_file():
                found = YamlEdit.describe(text(other), node, name)
                if found and found[1]:
                    return found[1]
        return ""

    def _add_running(self, rows):
        wanted = {}
        for row in rows:
            if row.kind != CAN:
                for node in row.nodes:
                    wanted.setdefault(node, []).append(row)
        for node, mine in wanted.items():
            if node not in self._asking or not self._asking[node].is_alive():
                given = (node, [row.name for row in mine])
                self._asking[node] = threading.Thread(target=self._ask, args=given, daemon=True)
                self._asking[node].start()
        until = time.monotonic() + PATIENCE
        for node in wanted:
            self._asking[node].join(max(0.0, until - time.monotonic()))
        for node, mine in wanted.items():
            running = self._told.get(node, {})
            for row in mine:
                if row.running is None and row.name in running:
                    row.running = running[row.name]

    def _ask(self, node, names):
        self._told[node] = self._nodes.read(node, names) or {}

    @staticmethod
    def _plain(value):
        """JSON has no NaN."""
        return str(value) if isinstance(value, float) and not math.isfinite(value) else value

    # -- the buttons -------------------------------------------------------------------------------
    def apply(self, changes):
        """The running nodes take the values, the files stay."""
        with self._lock:
            wanted = self._wanted(changes)
            self._only_live(wanted)
            return [self._result(row, *self._send(row, value)) for row, value in wanted]

    def save(self, changes):
        """Apply, and write what the rover took into the files, here and on the rover."""
        with self._lock:
            wanted = self._wanted(changes)
            self._only_live(wanted)
            results, good = [], []
            for row, value in wanted:
                result, reason = self._send(row, value)
                results.append(self._result(row, result, reason))
                if result != REFUSED:
                    good.append((row, value))
            self._write(good)
            return [self._copied(row, r) for (row, _), r in zip(wanted, results, strict=True)]

    def restart(self, changes):
        """Write the values and restart what reads them when it starts. Nothing brakes: the caller
        has asked the person."""
        with self._lock:
            wanted = self._wanted(changes)
            self._write(
                wanted, restarts=True
            )  # also sends the live ones and those a node rebuilds itself for
            stuck = [self._live.uncopied.get(row.file) for row, _ in wanted]
            if any(stuck):  # a restart would bring the old values back
                why = f"saved here only, nothing restarted: {next(filter(None, stuck))}"
                return [self._result(row, NOT_COPIED, why) for row, _ in wanted]
            kinds = {row.kind for row, _ in wanted}
            problem = ""
            if CAN in kinds:
                problem = self._restart_can()
            programs = sorted({n for row, _ in wanted for n in self._programs(row)})
            if programs and not problem:
                problem = self._restart(programs)
            result = REFUSED if problem else APPLIED
            done = [
                self._result(row, result, problem or ("" if row.nodes else NEXT_START))
                for row, _ in wanted
            ]
            return [self._copied(row, r) for (row, _), r in zip(wanted, done, strict=True)]

    def _copied(self, row, result):
        """The result of a save with where the file is now: here alone, or also on the rover."""
        if result["result"] == REFUSED or not self._live.to_rover:
            return result
        why = self._live.uncopied.get(row.file)
        if why:
            return {**result, "result": NOT_COPIED, "reason": f"saved here only: {why}"}
        said = f"{result['reason']}; " if result["reason"] else ""
        return {**result, "reason": f"{said}saved here and on the rover"}

    def _programs(self, row):
        if row.kind != PROGRAM:
            return []
        return [node for node in row.nodes if self._tables.kind(node, row.name) == PROGRAM]

    @staticmethod
    def _only_live(wanted):
        stuck = [row.name for row, _ in wanted if row.kind != LIVE]
        if stuck:
            raise ValueError(f"needs a restart: {', '.join(stuck)}")

    def _wanted(self, changes):
        """[(Row, value)] of a request; ValueError with the reason when one cannot be."""
        if not isinstance(changes, list) or not changes:
            raise ValueError("nothing is changed")
        try:
            rows = self.rows()
        except FilesError as error:
            raise ValueError(f"the files cannot be read: {error}") from None
        out = []
        for change in changes:
            row = rows.get(change.get("id")) if isinstance(change, dict) else None
            if row is None:
                raise ValueError("a value is no longer in the files: open the page again")
            value = self.typed(row, change.get("value"))
            for node in row.nodes:
                why = "" if row.kind == CAN else self._tables.refusal(node, row.name, value)
                if why:
                    raise ValueError(why)
            out.append((row, value))
        return out

    @staticmethod
    def typed(row, value):
        """The value as the type that the file has; ValueError when it is another."""
        old = row.value
        if isinstance(old, bool) or isinstance(value, bool):
            good = isinstance(old, bool) and isinstance(value, bool)
        elif isinstance(old, int | float) and isinstance(value, int | float):
            if not math.isfinite(value):
                raise ValueError(f"{row.name} is not a finite number")
            if isinstance(old, float):
                return float(value)
            good = float(value).is_integer()
            value = int(value) if good else value
        elif isinstance(old, list) and isinstance(value, list):
            as_float = any(isinstance(v, float) for v in old)
            kinds = {type(v) for v in old} or {type(v) for v in value}
            if as_float:
                value = [float(v) if type(v) is int else v for v in value]
            good = {type(v) for v in value} <= kinds
        else:
            good = isinstance(value, type(old)) or old is None
        if not good:
            kind = "a whole number" if type(old) is int else f"like {old!r}"
            raise ValueError(f"{row.name} must be {kind}")
        return value

    def _send(self, row, value):
        """(result, reason) of all nodes of a row: the worst one speaks."""
        answers = {node: self._nodes.send(node, {row.name: value}) for node in row.nodes}
        said = [(node, a[row.name]) for node, a in answers.items() if row.name in a]
        for node, answer in said:
            if answer.result not in (APPLIED, ABSENT):
                return REFUSED, f"{node}: {answer.reason}"
        if any(answer.result == APPLIED for _, answer in said):
            return APPLIED, ""
        return ABSENT, "no node of it runs: it counts from the next start"

    def _write(self, wanted, restarts=False):
        """Put the values into their files, then let LiveParams send, copy and remember them as one
        save. ValueError, with every file as it was, when one cannot be written or is refused."""
        before, after = {}, {}
        try:
            for row, value in wanted:
                path = self._repo / row.file
                if path not in before:
                    before[path] = after[path] = path.read_text(encoding="utf-8")
                if row.path:
                    after[path] = YamlEdit.replace_path(after[path], row.path, value)
                else:
                    after[path] = YamlEdit.replace(after[path], row.nodes[0], row.name, value)
        except EditError as error:
            raise ValueError(f"nothing is saved: {error}") from None
        for path, text in after.items():
            path.write_text(text, encoding="utf-8")
        self._live.look(restarts)
        if self._live.problem:  # such as a limit that a target may only lower
            problem = self._live.problem
            for path, text in before.items():
                path.write_text(text, encoding="utf-8")
            self._live.look()
            raise ValueError(f"nothing is saved: {problem}")

    @staticmethod
    def _result(row, result, reason):
        return {"id": row.id, "name": row.name, "result": result, "reason": reason}
