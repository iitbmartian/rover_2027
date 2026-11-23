#!/usr/bin/env python3
"""Fail if a file that git-lfs should hold is still a pointer file (git-lfs not installed)."""

import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
MAGIC = b"version https://git-lfs.github.com/spec/v1"


def main():
    out = subprocess.run(
        ["git", "lfs", "ls-files", "--name-only"], cwd=REPO, capture_output=True, text=True
    )
    if out.returncode != 0:
        print("check_lfs_pointers: git-lfs not available, install it (see docs/setup.md)")
        return 1
    bad = [f for f in out.stdout.split() if (REPO / f).read_bytes()[:41] == MAGIC]
    for f in bad:
        print("check_lfs_pointers: still a pointer file:", f)
    print(f"check_lfs_pointers: {len(bad)} pointer files")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
