"""The versions of the code on one computer, kept by git in a folder of their own.

It is not the .git of the checkout: the branches, index and history of a person stay as they are.
"""

import os
import subprocess
import tempfile
from pathlib import Path

HEAD = "refs/heads/rover"  # the newest version
BASE = "refs/rover/base"  # on a laptop: the version its folder had after the last sync
OFFER = "refs/rover/offer"  # sent, but not a version yet
PLACE = ".rover/code.git"  # in the home folder of every rover computer
NAME = "rover sync"


class StoreError(Exception):
    """git did not do what was asked; the text is for the person."""


class CodeStore:
    """Files as git objects, without filters: a mesh is kept whole, not as a Git LFS pointer.

    An entry is (mode, object id); entries are {path: entry}.

    Example:
        >>> store = CodeStore(Path.home() / PLACE).open()
        >>> store.number(store.read(HEAD))
        42
    """

    def __init__(self, folder):
        self.folder = Path(folder)

    def open(self):
        """Make it when it is missing."""
        if not (self.folder / "HEAD").is_file():
            self.folder.parent.mkdir(parents=True, exist_ok=True)
            self._run(["git", "init", "-q", "--bare", str(self.folder)])
        return self

    def git(self, *words, data=b"", cwd=None, env=None) -> bytes:
        return self._run(["git", "--git-dir", str(self.folder), *words], data, cwd, env).stdout

    @staticmethod
    def _run(words, data=b"", cwd=None, env=None, good=(0,)):
        mine = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        mine |= {f"GIT_{who}_NAME": NAME for who in ("AUTHOR", "COMMITTER")}
        mine |= {f"GIT_{who}_EMAIL": "" for who in ("AUTHOR", "COMMITTER")}
        done = subprocess.run(
            words, input=data, capture_output=True, cwd=cwd, env={**mine, **(env or {})}
        )
        if done.returncode not in good:
            said = done.stderr.decode(errors="replace").strip().splitlines()
            raise StoreError(said[-1] if said else f"{' '.join(words[:4])} failed")
        return done

    # -- versions ------------------------------------------------------------------------------
    def read(self, name) -> str:
        """The commit a name stands for; "" when there is none."""
        words = ["git", "--git-dir", str(self.folder), "rev-parse", "-q", "--verify"]
        return self._run([*words, f"{name}^{{commit}}"], good=(0, 1)).stdout.decode().strip()

    def point(self, name, commit, before=None):
        """Let a name stand for a commit. before: refuse when it stands for another one by now."""
        self.git("update-ref", name, commit, *([before or "0" * 40] if before is not None else []))

    def number(self, commit) -> int:
        """The version number: how many versions lead to it."""
        return int(self.git("rev-list", "--count", "--first-parent", commit)) if commit else 0

    def commit(self, tree, parent="", message="snapshot") -> str:
        words = ["commit-tree", tree, *(["-p", parent] if parent else []), "-F", "-"]
        return self.git(*words, data=message.encode()).decode().strip()

    def message(self, commit) -> str:
        return self.git("log", "-1", "--format=%B", commit).decode().strip()

    def tree(self, commit) -> str:
        return self.git("rev-parse", f"{commit}^{{tree}}").decode().strip()

    def entries(self, commit) -> dict:
        """The files of a commit or a tree; none for ""."""
        found = {}
        for line in self.git("ls-tree", "-r", "-z", commit).split(b"\0") if commit else ():
            if line:
                about, _, path = line.partition(b"\t")
                mode, _, name = about.decode().split(" ")
                found[os.fsdecode(path)] = (mode, name)
        return found

    def merge(self, base, mine, theirs) -> tuple:
        """(tree, paths that both changed in the same lines). Files are compared by their path."""
        words = ["git", "--git-dir", str(self.folder), "-c", "merge.renames=false", "merge-tree"]
        words += ["--write-tree", "--name-only", "--no-messages", "-z", f"--merge-base={base}"]
        done = self._run([*words, mine, theirs], good=(0, 1))
        tree, *paths = (part for part in done.stdout.split(b"\0") if part)
        return tree.decode(), sorted({os.fsdecode(path) for path in paths})

    # -- files ---------------------------------------------------------------------------------
    def add(self, root, files) -> dict:
        """Keep these files of a folder. files: {path: mode}. Returns their entries."""
        plain = [path for path, mode in files.items() if mode != "120000"]
        listing = b"".join(os.fsencode(path) + b"\n" for path in plain)
        words = ["hash-object", "-w", "--no-filters", "--stdin-paths"]
        names = self.git(*words, data=listing, cwd=root).decode().split() if plain else []
        found = {path: (files[path], name) for path, name in zip(plain, names, strict=True)}
        for path in files.keys() - found.keys():
            target = os.fsencode(os.readlink(Path(root, path)))
            name = self.git("hash-object", "-w", "--stdin", data=target).decode().strip()
            found[path] = (files[path], name)
        return found

    def write(self, entries) -> str:
        """The tree that holds these entries."""
        lines = [
            f"{mode} {name}\t".encode() + os.fsencode(path) + b"\0"
            for path, (mode, name) in entries.items()
        ]
        with tempfile.TemporaryDirectory() as folder:
            index = {"GIT_INDEX_FILE": str(Path(folder, "index"))}
            self.git("update-index", "-z", "--index-info", data=b"".join(lines), env=index)
            return self.git("write-tree", env=index).decode().strip()

    def contents(self, names) -> dict:
        """{object id: its bytes}."""
        names = sorted(set(names))
        text = self.git("cat-file", "--batch", data="".join(f"{n}\n" for n in names).encode())
        found, at = {}, 0
        for name in names:
            end = text.index(b"\n", at)
            size = int(text[at:end].split(b" ")[2])
            found[name] = text[end + 1 : end + 1 + size]
            at = end + size + 2
        return found


def changes(before, after) -> list:
    """What turns one set of entries into another: (new, changed or deleted, path), by path."""
    found = [("new" if p not in before else "changed", p) for p, e in after.items()
             if before.get(p) != e]  # fmt: skip
    return sorted(
        found + [("deleted", p) for p in before.keys() - after.keys()], key=lambda c: c[1]
    )
