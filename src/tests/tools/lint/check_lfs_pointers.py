#!/usr/bin/env python3
"""Fail if a file that git-lfs should hold is still a pointer file (git-lfs not installed)."""

import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
MAGIC = b"version https://git-lfs.github.com/spec/v1"


def main():
    out = subprocess.run(
        ["git", "lfs", "ls-files", "--name-only"], cwd=REPO, capture_output=True, text=True
    )
    if out.returncode != 0:
        print("check_lfs_pointers: git-lfs is not available, run: sudo apt install git-lfs")
        return 1
    # the list comes from the last commit, so a file may have been deleted since
    files = [f for f in out.stdout.splitlines() if (REPO / f).is_file()]
    bad = [f for f in files if (REPO / f).read_bytes().startswith(MAGIC)]
    for f in bad:
        print("check_lfs_pointers: still a pointer file:", f)
    print(f"check_lfs_pointers: {len(bad)} pointer files")
    if bad:
        print("fix: git lfs install && git lfs pull")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
