#!/usr/bin/env python3
"""Download the coverage of the newest successful run on main.

usage: baseline_fetch.py FOLDER

Exit 0 with the file, or with a note when main has no stored result yet. Exit 1 when a gh command
fails, so a broken lookup cannot pass as a missing baseline. Needs GH_TOKEN.
"""

import subprocess
import sys
from dataclasses import dataclass

ARTIFACT = "coverage-baseline"
ABSENT = ("no valid artifacts", "no artifact matches")  # what gh says for a run without it
LIST = (
    "gh run list --workflow ci.yml --branch main --event push --status success --limit 10 "
    "--json databaseId --jq .[].databaseId"
).split()


@dataclass(frozen=True)
class Reply:
    code: int
    out: str
    error: str


class LookupFailed(RuntimeError):
    pass


def shell(command):
    done = subprocess.run(command, capture_output=True, text=True)
    return Reply(done.returncode, done.stdout, done.stderr)


class BaselineFetch:
    def __init__(self, run, folder):
        self._run = run
        self._folder = folder

    def run(self):
        """The id of the run whose coverage was downloaded, None when there is none yet."""
        listed = self._run(LIST)
        if listed.code:
            raise LookupFailed(f"gh run list failed: {listed.error.strip()}")
        for run in listed.out.split():
            command = ["gh", "run", "download", run, "--name", ARTIFACT, "--dir", self._folder]
            got = self._run(command)
            if not got.code:
                return run
            if not any(words in got.error for words in ABSENT):
                raise LookupFailed(f"gh run download {run} failed: {got.error.strip()}")
        return None


def main():
    try:
        run = BaselineFetch(shell, sys.argv[1]).run()
    except (LookupFailed, OSError) as error:
        print(f"::error::coverage of main: {error}")
        return 1
    if run is None:
        print("::notice::coverage of main: no baseline yet, package numbers are only reported")
    else:
        print(f"coverage of main: taken from run {run}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
