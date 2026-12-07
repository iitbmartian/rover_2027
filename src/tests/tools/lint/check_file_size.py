#!/usr/bin/env python3
"""Fail on tracked files over the size limit that are not stored in git-lfs."""

import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
LIMIT = 2 * 1024 * 1024


def lfs_files():
    out = subprocess.run(
        ["git", "lfs", "ls-files", "--name-only"], cwd=REPO, capture_output=True, text=True
    )
    # one path per line: a path may contain spaces
    return set(out.stdout.splitlines()) if out.returncode == 0 else set()


def main():
    tracked = subprocess.run(
        ["git", "ls-files"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.split("\n")
    lfs = lfs_files()
    bad = [
        f
        for f in tracked
        if f and f not in lfs and (REPO / f).is_file() and (REPO / f).stat().st_size > LIMIT
    ]
    for f in bad:
        print("check_file_size: over 2 MB and not in LFS:", f)
    print(f"check_file_size: {len(bad)} files over the limit")
    if bad:
        print(
            "fix: track the file type with git lfs track, then add the file again. "
            "Rosbags are not committed"
        )
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
