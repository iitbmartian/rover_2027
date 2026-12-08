#!/usr/bin/env python3
"""Commit the rendered badges to the branch `badges` and push it.

usage: publish_badges.py OUT_DIR

Publishes on a push to main of the repository named in badges.yaml, and otherwise does nothing.
The commit is built from git objects, so the checkout and its index stay as they are. A first
publish creates a branch without history. A branch holding any other file is refused, and the
push is a plain one, which git rejects when the branch moved. Exit 1 when refused or git fails.
"""

import os
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
SETTINGS = Path(__file__).with_name("badges.yaml")
PLAIN_FILE = "100644 blob"


class Refused(RuntimeError):
    pass


@dataclass(frozen=True)
class PublishSettings:
    repository: str
    branch: str
    author: str
    email: str
    files: tuple = ("coverage.md", "coverage.svg")
    retired: tuple = ()  # published once and now removed from the branch
    repo_root: Path = REPO

    @classmethod
    def load(cls, path=SETTINGS):
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        names = (data["repository"], data["branch"], data["author"], data["email"])
        return cls(*names, retired=tuple(data["retired"]))


class BadgePublisher:
    def __init__(self, checkout, rendered, settings, env, remote="origin"):
        self._checkout = checkout
        self._rendered = Path(rendered)
        self._settings = settings
        self._env = env
        self._remote = remote

    @property
    def _ref(self):
        return f"refs/heads/{self._settings.branch}"

    def run(self):
        """What happened, as one line."""
        if not self._allowed():
            return "badges: not a push to main of this repository, nothing published"
        missing = [n for n in self._settings.files if not (self._rendered / n).is_file()]
        if missing:
            raise Refused(f"not rendered: {', '.join(missing)}")
        parent = self._parent()
        tree = self._tree()
        if parent and self._git("rev-parse", f"{parent}^{{tree}}") == tree:
            return "badges: unchanged, nothing published"
        commit = self._commit(tree, parent)
        self._git("push", self._remote, f"{commit}:{self._ref}")
        return f"badges: pushed {commit[:7]} to {self._settings.branch}"

    def _allowed(self):
        wanted = {
            "GITHUB_EVENT_NAME": "push",
            "GITHUB_REF": "refs/heads/main",
            "GITHUB_REPOSITORY": self._settings.repository,
        }
        return all(self._env.get(key) == value for key, value in wanted.items())

    def _parent(self):
        """The commit of the published branch, None before the first publish."""
        if not self._git("ls-remote", self._remote, self._ref):
            return None
        self._git("fetch", "--no-tags", "--depth=1", self._remote, self._ref)
        parent = self._git("rev-parse", "FETCH_HEAD")
        known = (*self._settings.files, *self._settings.retired)
        other = [
            path
            for kind, path in self._entries(parent)
            if path not in known or not kind.startswith(PLAIN_FILE)
        ]
        if other:
            raise Refused(f"{self._settings.branch} holds other content: {', '.join(other)}")
        return parent

    def _entries(self, commit):
        listed = self._git("ls-tree", "-r", commit)
        return [line.split("\t", 1) for line in listed.splitlines()]

    def _tree(self):
        lines = []
        for name in sorted(self._settings.files):
            blob = self._git("hash-object", "-w", "--no-filters", str(self._rendered / name))
            lines.append(f"{PLAIN_FILE} {blob}\t{name}\n")
        return self._git("mktree", feed="".join(lines))

    def _commit(self, tree, parent):
        message = f"📝 Update badges for {self._env.get('GITHUB_SHA', 'unknown')[:7]}"
        parents = ["-p", parent] if parent else []
        return self._git("commit-tree", tree, *parents, "-m", message)

    def _git(self, *words, feed=""):
        who = {"NAME": self._settings.author, "EMAIL": self._settings.email}
        env = {**os.environ}
        for role in ("AUTHOR", "COMMITTER"):
            env.update({f"GIT_{role}_{key}": value for key, value in who.items()})
        # bytes in: text mode on Windows would put a carriage return into the file names
        done = subprocess.run(
            ["git", *words],
            cwd=self._checkout,
            env=env,
            input=feed.encode(),
            capture_output=True,
        )
        if done.returncode:
            error = done.stderr.decode(errors="replace").strip()
            raise Refused(f"git {words[0]} failed: {error}")
        return done.stdout.decode().strip()


def main():
    publisher = BadgePublisher(REPO, sys.argv[1], PublishSettings.load(), os.environ)
    try:
        print(publisher.run())
    except Refused as error:
        print(f"::error::badges: {error}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
