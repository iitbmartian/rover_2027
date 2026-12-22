"""The laptop's side of a sync: take what is newer, send what is its own, show one table."""

import hashlib
import socket
import subprocess
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import yaml

from .device import Order, Row
from .folder import CodeFolder
from .store import BASE, OFFER, CodeStore, StoreError, changes

TRIES = 3  # another laptop may send a version between our look and our send
SHOWN = 12  # paths of one list


@dataclass(frozen=True)
class Settings:
    """configs/stack/sync.yaml."""

    copies: tuple
    never: tuple

    @classmethod
    def load(cls, path):
        try:
            data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
            return cls(tuple(data["copies"]), tuple(data["never"]))
        except (OSError, yaml.YAMLError, KeyError, TypeError) as error:
            raise StoreError(f"{path} cannot be read: {error!r}") from error


class LaptopStore:
    """The version store of one checkout of this laptop, shared by rover sync and the panel."""

    @staticmethod
    def of(repo, home=None) -> CodeStore:
        """Example: LaptopStore.of(Path("~/rover_2027").expanduser())"""
        repo = Path(repo).resolve()
        mark = hashlib.sha256(str(repo).encode()).hexdigest()[:8]
        place = Path(home or Path.home()) / ".rover" / "sync" / f"{repo.name}-{mark}.git"
        return CodeStore(place).open()


@dataclass(frozen=True)
class Wish:
    """The options of rover sync."""

    preview: bool = False
    yes: bool = False
    force: bool = False
    build: bool = True
    every: bool = False
    first: str = ""  # for a folder that never synced: send or take


@dataclass(frozen=True)
class Joined:
    """The laptop's files and the primary's, brought together."""

    tree: str
    sent: list  # changes of the laptop, for the primary
    taken: list  # changes of the primary, for the laptop


class LaptopSync:
    """Example:
    >>> LaptopSync(repo, settings, primary, copies, remote, out.line).run(Wish(preview=True))
    0
    """

    def __init__(self, repo, settings, primary, copies, remote, say, ask=input, home=None):
        """primary: {name, checkout}; copies: [{name, target, checkout}]; remote: of the primary."""
        self._repo, self._settings = Path(repo).resolve(), settings
        self._primary, self._copies, self._remote = primary, copies, remote
        self._say, self._ask = say, ask
        self._kept = Path(home or Path.home()) / ".rover" / "kept"
        self._store = LaptopStore.of(self._repo, home)  # one for each checkout of this laptop
        self._folder = CodeFolder(self._repo, settings.never)

    def run(self, wish) -> int:
        """0 when every computer that answers has the version, or would take it."""
        for _ in range(TRIES):
            code = self._once(wish)
            if code is not None:
                return code
            self._say("another laptop sent a version meanwhile: once more")
        raise StoreError("other laptops keep sending versions: try again in a minute")

    def _once(self, wish):
        store, name = self._store, self._primary["name"]
        before = self._remote.head()
        if before:
            self._remote.fetch(store)
        now = self._folder.entries(store)
        joined = self._join(now, before, wish)
        version = before
        if not before or joined.tree != store.tree(before):
            version = store.commit(joined.tree, before, self._about())
        self._list(f"to {name}", joined.sent)
        self._list(f"from {name}, into this folder", joined.taken)
        order = Order(version, store.number(version), self._settings.never, look=True)
        order = replace(order, force=wish.force, build=wish.build, every=wish.every)
        if version != before:
            self._remote.send(store, version, OFFER)
        rows = self._deliver(order, before)
        if rows is None:
            return None
        if wish.preview:
            self._table(rows, order.number)
            return 0 if all(row.good for row in rows) else 1
        if not self._agreed(wish, joined, rows, order.number):
            self._say("nothing is changed")
            return 1
        rows = self._deliver(replace(order, look=False, agreed=True), before)
        if rows is None:
            return None
        self._take(now, joined, version)
        self._table(rows, order.number)
        return 0 if all(row.good for row in rows) else 1

    # -- bringing both sides together ----------------------------------------------------------
    def _join(self, now, before, wish) -> Joined:
        store = self._store
        mine = store.write(now)
        if not before:
            return Joined(mine, changes({}, now), [])
        theirs = store.entries(before)
        base = store.read(BASE)
        if not base:
            base = self._first(mine, before, changes(theirs, now), wish)
        tree, both = store.merge(base, store.commit(mine), before)
        if both:
            raise StoreError(
                f"you and {self._primary['name']} changed the same lines of {', '.join(both)}. "
                f"Nothing is sent. {self._who(before)}"
            )
        wanted = store.entries(tree)
        return Joined(tree, changes(theirs, wanted), changes(now, wanted))

    def _first(self, mine, before, differs, wish) -> str:
        """The base for a folder that never synced: nobody can tell which side is newer."""
        choice = wish.first if differs else "send"
        if not choice:
            name = self._primary["name"]
            raise StoreError(
                f"this folder never synced, and {len(differs)} files differ from {name}. "
                f"{self._who(before)} Say which side counts: rover sync --first send (this "
                f"folder) or --first take ({name})"
            )
        return before if choice == "send" else self._store.commit(mine)

    def _who(self, version) -> str:
        first, *_ = self._store.message(version).splitlines()
        return f"The version there, {self._store.number(version)}, is {first}."

    def _about(self) -> str:
        """Who sends it, and from where in the history of the repository."""

        def git(*words):
            done = subprocess.run(
                ["git", "-C", str(self._repo), *words], capture_output=True, text=True
            )
            return done.stdout.strip()

        branch = git("branch", "--show-current") or "no branch"
        return f"from {socket.gethostname()}, {branch} {git('rev-parse', '--short', 'HEAD')}"

    def _take(self, now, joined, version):
        """The primary's changes into this folder. Last: until then a failure changes nothing
        here, and the next sync brings them."""
        if joined.taken:
            latest = self._folder.entries(self._store)
            if any(latest.get(path) != now.get(path) for _, path in joined.taken):
                raise StoreError("this folder changed during the sync: run rover sync once more")
            wanted = dict(latest)
            for kind, path in joined.taken:
                wanted.pop(path, None)
                if kind != "deleted":
                    wanted[path] = self._store.entries(joined.tree)[path]
            lost = [path for kind, path in joined.taken if kind != "new"]
            place = self._kept / version[:8]
            self._folder.keep(lost, place)
            self._folder.bring(self._store, latest, wanted)
            if lost:
                self._say(f"the replaced files of this folder are in {place}")
        self._store.point(BASE, version)

    # -- the primary ---------------------------------------------------------------------------
    def _deliver(self, order, before):
        """The rows of the primary and its copies; None when its version is another one by now."""
        asked = {**self._primary, "copies": self._copies, "before": before}
        answer = self._remote.far(order.version, {**asked, "order": asdict(order)})
        return None if answer["moved"] else [Row(**row) for row in answer["rows"]]

    # -- words ---------------------------------------------------------------------------------
    def _agreed(self, wish, joined, rows, number) -> bool:
        self._table(rows, number)
        quiet = not joined.sent and not joined.taken and not any(r.files or r.own for r in rows)
        if wish.yes or quiet:
            return True
        try:
            return self._ask("sync? [y/N] ").strip().lower() in ("y", "yes")
        except EOFError:
            self._say("no terminal to ask in: use --yes")
            return False

    def _list(self, title, found):
        if found:
            self._say(f"{title}: {len(found)} files")
            self._paths([f"{kind:8} {path}" for kind, path in found])

    def _paths(self, lines):
        for line in lines[:SHOWN]:
            self._say(f"  {line}")
        if len(lines) > SHOWN:
            self._say(f"  and {len(lines) - SHOWN} more")

    def _table(self, rows, number):
        self._say(f"version {number}")
        for row in rows:
            has = f"has {row.number}" if row.number else "has none"
            files = f", {row.files} files" if row.files else ""
            self._say(f"  {row.computer:8} {has:9} {row.state}{files}")
            if row.own:
                self._say(f"  {'':8} made or changed there by hand, copied aside first:")
                self._paths([f"{'':8}  {path}" for path in row.own])
            for line in row.lines:
                self._say(f"    {line}")
