#!/usr/bin/env python3
"""Print the packages a change touches, or "all" when the change can affect everything.

usage: affected.py <base-ref>

Compares HEAD with <base-ref>. A change outside src/, or a file in src/ that belongs to no package,
affects everything. The output feeds `colcon build --packages-above-and-dependencies` and
`.claude/tools/run_layer.py`, which add the packages that depend on the ones listed.
"""

import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"


def package_dirs():
    found = {}
    for xml in SRC.glob("**/package.xml"):
        if (xml.parent / "COLCON_IGNORE").exists():
            continue
        found[xml.parent.relative_to(REPO)] = ET.parse(xml).getroot().findtext("name").strip()
    return found


def changed_files(base):
    out = subprocess.run(
        ["git", "diff", "--name-only", f"{base}...HEAD"],
        cwd=REPO,
        capture_output=True,
        text=True,
        check=True,
    )
    return [Path(line) for line in out.stdout.splitlines() if line]


TESTS = Path("src/tests")
LOCALISATION = Path("src/autonomy/rover_localisation")


def affected(files, packages):
    """src/tests/<group>/<package> counts as a change to that package. The helpers affect all."""
    names = set()
    for f in files:
        if not f.parts or f.parts[0] != "src":
            return "all"
        if TESTS in f.parents:
            mirrored = Path("src", *f.parts[2:])
            tested = next((n for d, n in packages.items() if d in mirrored.parents), None)
            if tested is None and len(f.parts) > 4:  # a localisation package, one folder deeper
                folder = LOCALISATION / f.parts[3]
                tested = packages.get(folder)
            if tested is not None:
                names.add(tested)
                continue
        owner = next((n for d, n in packages.items() if d == f or d in f.parents), None)
        if owner is None or owner == "rover_test_utils":
            return "all"
        names.add(owner)
    return " ".join(sorted(names))


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    print(affected(changed_files(sys.argv[1]), package_dirs()))


if __name__ == "__main__":
    main()
