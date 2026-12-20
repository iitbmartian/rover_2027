#!/usr/bin/env python3
"""Fail when rover_msgs changes in a way that breaks a user of it, compared with origin/main.

A message in use only grows: fields and constants may be added. A removed field or constant, a
rename, a type change, a new constant value, a changed, added or removed default of an old field, or
a new order of the old fields fails. A message that nothing uses is deleted: a removed file passes
when no code names its type any more. Without origin/main there is nothing to compare with: that
passes with a note, and fails in CI.

The branches listed under message_check.skip_branches in tools/config.yaml (a name prefix each) skip
the check: the branch comes from GITHUB_HEAD_REF (pull requests), GITHUB_REF_NAME (pushes) or the
current git branch (local runs).
"""

import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
BASE = "origin/main"
PACKAGE = "src/interfaces/rover_msgs"
SUFFIXES = (".msg", ".srv", ".action")
# files that can use a type; Markdown is left out, as reports and plans name old types
USER_FILES = ("*.py", "*.cpp", "*.hpp", "*.h", "*.cs", "*.ts", "*.yaml", "*.xml")
# the text of a line before its comment; a '#' inside quotes is part of a default
CODE = re.compile(r"""(?:"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'|[^#"']|["'])*""")
CONSTANT = re.compile(r"^(\S+)\s+([A-Z][A-Z0-9_]*)\s*=\s*(.*)$")


@dataclass(frozen=True)
class Part:
    """One section of an interface file: a message, or a request or response."""

    fields: tuple  # (name, type) in file order
    constants: dict  # name -> (type, value)
    defaults: dict  # field name -> default, for the fields that have one


@dataclass(frozen=True)
class Interface:
    parts: tuple

    @classmethod
    def parse(cls, text):
        sections = [[]]
        for line in text.splitlines():
            if line.strip() == "---":
                sections.append([])
            else:
                sections[-1].append(line.strip())
        return cls(tuple(map(cls._part, sections)))

    @staticmethod
    def _part(lines):
        fields, constants, defaults = [], {}, {}
        for line in lines:
            constant = CONSTANT.match(line)
            if constant:
                kind, name, value = constant.groups()
                if not kind.startswith("string"):  # a string value keeps its '#'
                    value = value.split("#")[0]
                constants[name] = (kind, value.strip())
                continue
            code = line if line.startswith("string") else line.split("#")[0]
            words = CODE.match(code).group().split(maxsplit=2)
            if len(words) >= 2:
                fields.append((words[1], words[0]))
            if len(words) == 3:
                defaults[words[1]] = words[2].strip()
        return Part(tuple(fields), constants, defaults)


class MessageCheck:
    """old and new are {file name: text} of the interface files; users(type) lists its users.

    Example:
        >>> MessageCheck({"msg/Old.msg": "bool a"}, {}, lambda kind: ["node.py"]).problems()
        ['msg/Old.msg: removed, but still used in node.py']
    """

    def __init__(self, old, new, users):
        self._old = old
        self._new = new
        self._users = users

    def problems(self):
        found = []
        for name, text in sorted(self._old.items()):
            if name not in self._new:
                users = self._users(Path(name).stem)
                if users:
                    found.append(f"{name}: removed, but still used in {', '.join(users)}")
                continue
            before, after = Interface.parse(text), Interface.parse(self._new[name])
            if len(before.parts) != len(after.parts):
                found.append(f"{name}: the number of --- sections changed")
                continue
            for old, new in zip(before.parts, after.parts, strict=True):
                found += [f"{name}: {p}" for p in self._part_problems(old, new)]
        return found

    @staticmethod
    def _part_problems(old, new):
        types = dict(new.fields)
        for name, kind in old.fields:
            if name not in types:
                yield f"field {name} is gone"
            elif types[name] != kind:
                yield f"field {name} was {kind}, is {types[name]}"
            if name in types and old.defaults.get(name) != new.defaults.get(name):
                was, now = (p.defaults.get(name, "none") for p in (old, new))
                yield f"the default of {name} was {was}, is {now}"
        before = [n for n, _ in old.fields if n in types]
        kept = [n for n, _ in new.fields if n in before]
        if kept != before:
            yield f"the order of the fields changed from {before} to {kept}"
        for name, value in old.constants.items():
            if name not in new.constants:
                yield f"constant {name} is gone"
            elif new.constants[name] != value:
                yield f"constant {name} was {value}, is {new.constants[name]}"


class SkippedBranches:
    """The branches that skip the check, by name prefix.

    Example:
        >>> SkippedBranches(["boards-restructure/"]).matching("boards-restructure/3-x")
        'boards-restructure/3-x'
    """

    def __init__(self, prefixes):
        self._prefixes = tuple(prefixes)

    @classmethod
    def read(cls, root):
        data = yaml.safe_load((Path(root) / "tools" / "config.yaml").read_text(encoding="utf-8"))
        return cls(data.get("message_check", {}).get("skip_branches", []))

    def matching(self, branch):
        """The branch when it is listed, otherwise None."""
        return branch if branch and branch.startswith(self._prefixes) else None


class Repository:
    def __init__(self, root):
        self._root = root

    def branch(self):
        """The checked out branch, "" when HEAD is detached or there is no repository."""
        found = self._git("rev-parse", "--abbrev-ref", "HEAD")
        name = found.stdout.strip()
        return "" if found.returncode or name == "HEAD" else name

    def _git(self, *words):
        return subprocess.run(
            ["git", "-c", f"safe.directory={self._root}", *words],
            cwd=self._root,
            capture_output=True,
            text=True,
            encoding="utf-8",
        )

    def at(self, ref):
        """The interface files of rover_msgs at ref, None when the ref is not there."""
        if self._git("rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}").returncode:
            return None
        listed = self._git("ls-tree", "-r", "--name-only", ref, "--", PACKAGE).stdout.split()
        return {
            path[len(PACKAGE) + 1 :]: self._git("show", f"{ref}:{path}").stdout
            for path in listed
            if path.endswith(SUFFIXES)
        }

    def now(self):
        folder = self._root / PACKAGE
        return {
            path.relative_to(folder).as_posix(): path.read_text(encoding="utf-8")
            for path in folder.rglob("*")
            if path.suffix in SUFFIXES
        }

    def users(self, kind):
        """The files that name the type: code that also names rover_msgs, and other interfaces."""
        both = ("--all-match", "-e", "rover_msgs", "-e", kind)
        code = self._git("grep", "-lwI", *both, "--", *USER_FILES)
        nested = self._git("grep", "-lwI", "-e", kind, "--", PACKAGE, ":!*.md")
        return sorted({*code.stdout.split("\n"), *nested.stdout.split("\n")} - {""})


def current_branch(repository, environ):
    """The pull request branch, the pushed branch or the checked out one; "" when there is none."""
    return environ.get("GITHUB_HEAD_REF") or environ.get("GITHUB_REF_NAME") or repository.branch()


def main(root=REPO, environ=os.environ):
    repository = Repository(root)
    branch = SkippedBranches.read(root).matching(current_branch(repository, environ))
    if branch:
        print(f"message_check: skipped on {branch} (tools/config.yaml)")
        return 0
    old = repository.at(BASE)
    if old is None:
        required = environ.get("GITHUB_ACTIONS") == "true"
        print(f"message_check: no {BASE} here, nothing compared")
        if required:
            print("fix: fetch main before the rules (checkout with fetch-depth: 0)")
        return 1 if required else 0
    errors = MessageCheck(old, repository.now(), repository.users).problems()
    for error in errors:
        print("message_check:", error)
    print(f"message_check: {len(old)} files of {BASE}, {len(errors)} problems")
    if errors:
        print("fix: only add fields and constants to a message in use. For a breaking change, add")
        print("     a new message name, move every user to it and delete the old message")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
