#!/usr/bin/env python3
"""Copy this checkout to the Pi and rebuild only the packages that changed.

    tools/pi/sync.py            # copy, then build what changed
    tools/pi/sync.py --dry-run  # show what would be copied and built
    tools/pi/sync.py --all      # copy, then build everything

The address and the folder of the Pi are the ones of `rover connect --setup pi`; --pi or PI names
another Pi, --dir another folder.

The build is always `colcon build --symlink-install`, without tests. A package is rebuilt only
when a change needs it: an edit to an existing Python, YAML or launch file is live at once
through the symlinks (restart the node). A new or deleted file (a deleted one also clears the
package's build folder), or a change to C++, CMakeLists.txt, package.xml, setup.py or setup.cfg,
rebuilds the package. A change to messages (msg, srv, action) or C++ headers also rebuilds every
package that depends on it. rover_tests is never built on the Pi.
"""

import argparse
import os
import re
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(1, str(ROOT / "tools"))

from connect.profiles import Profiles  # noqa: E402
from connect.ssh_command import SshCommand  # noqa: E402
from stack.network import ComputersError  # noqa: E402

EXCLUDES = [
    "/build",
    "/install",
    "/log",
    "/test-results",
    "/bags",
    "/.git",
    "/firmware",
    "__pycache__",
    ".ruff_cache",
    ".pytest_cache",
]
LIVE_SUFFIXES = {
    ".py",
    ".yaml",
    ".yml",
    ".json",
    ".md",
    ".txt",
    ".rviz",
    ".urdf",
    ".xacro",
    ".sdf",
    ".csv",
}
ALWAYS_BUILD = {"setup.py", "setup.cfg", "CMakeLists.txt", "package.xml"}
DEPENDENTS_PARTS = {"msg", "srv", "action", "include"}
DEPENDENTS_FILES = {"package.xml", "CMakeLists.txt"}
OUTSIDE_PACKAGES = {"configs": "rover_configs"}  # folders installed by a package elsewhere
SKIP = {"rover_tests"}


def rsync(target, remote_dir, dry_run):
    """Run rsync and return (kind, path) for each changed file; kind is new, changed or deleted."""
    command = ["rsync", "-ac", "--delete", "--itemize-changes", "--out-format=%i %n"]
    command += [f"--exclude={e}" for e in EXCLUDES]
    command += ["-n"] if dry_run else []
    command += ["-e", SshCommand(target, ask=True).shell]
    command += [f"{ROOT}/", f"{target}:{remote_dir}/"]
    out = subprocess.run(command, check=True, capture_output=True, text=True).stdout
    changes = []
    for line in out.splitlines():
        flags, _, path = line.partition(" ")
        if path.endswith("/"):
            continue
        if flags.startswith("*deleting"):
            changes.append(("deleted", path.strip()))
        elif flags[1:2] == "f":
            changes.append(("new" if "+++" in flags else "changed", path))
    return changes


def package_of(path):
    """(package name, path inside the package) or None for files outside every package."""
    parts = Path(path).parts
    if parts and parts[0] in OUTSIDE_PACKAGES:
        return OUTSIDE_PACKAGES[parts[0]], Path(*parts[1:])
    folder = (ROOT / path).parent
    while folder != ROOT and ROOT in folder.parents:
        manifest = folder / "package.xml"
        if manifest.exists():
            name = re.search(r"<name>\s*(\S+)\s*</name>", manifest.read_text())
            return (name.group(1) if name else folder.name), (ROOT / path).relative_to(folder)
        folder = folder.parent
    return None


def plan(changes):
    """(packages to rebuild, those whose dependents too, those that lost a file)."""
    build, dependents, removed = set(), set(), set()
    for kind, path in changes:
        found = package_of(path)
        if not found or found[0] in SKIP:
            continue
        name, inner = found
        if kind == "deleted":
            removed.add(name)  # the old build folder still points at the file
        edited = kind == "changed" and inner.name not in ALWAYS_BUILD
        if not (edited and inner.suffix in LIVE_SUFFIXES):
            build.add(name)
        if DEPENDENTS_PARTS & set(inner.parts[:-1]) or inner.name in DEPENDENTS_FILES:
            dependents.add(name)
    return build, dependents, removed


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--pi", default=os.environ.get("PI"), help="user@address")
    parser.add_argument("--dir", help="checkout folder on the Pi")
    parser.add_argument("-n", "--dry-run", action="store_true", help="show, copy and build nothing")
    parser.add_argument("--all", action="store_true", help="build every package")
    parser.add_argument("--no-build", action="store_true", help="copy only")
    args = parser.parse_args()
    try:
        profiles = Profiles.of(ROOT)
        profiles.take_over()
        computers = profiles.computers()
        args.pi = args.pi or computers.reach("pi").target
        args.dir = args.dir or computers.checkout_on("pi")
    except ComputersError as error:
        sys.exit(str(error))
    print(f"to {args.dir} on the Pi", flush=True)

    changes = rsync(args.pi, args.dir, args.dry_run)
    for kind, path in changes:
        print(f"{kind:8} {path}")
    print(f"{len(changes)} files {'would change' if args.dry_run else 'copied'}")

    build, dependents, removed = plan(changes)
    if args.no_build or (not args.all and not build):
        print("nothing to build" if not build else "build skipped")
        return
    skip = " ".join(f"--packages-skip {p}" for p in sorted(SKIP))
    if args.all:
        selection = skip
    else:
        above = " ".join(sorted(dependents))
        listing = f"colcon list --names-only --packages-above {above} | grep -vx rover_tests"
        extra = f"$({listing})" if above else ""
        selection = f"--packages-select {' '.join(sorted(build))} {extra}"
    told = "all" if args.all else ", ".join(sorted(build))
    if dependents and not args.all:
        told += f" and what depends on {', '.join(sorted(dependents))}"
    print(f"build: {told}")
    if args.dry_run:
        return
    clean = "".join(f"rm -rf build/{p} install/{p} && " for p in sorted(removed))
    remote = (
        f"cd {args.dir} && {clean}source /opt/ros/jazzy/setup.bash && "
        "colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF "
        f"--event-handlers console_cohesion- status- {selection} 2>&1 | tail -15"
    )
    command = SshCommand(args.pi, ask=True).run(f"bash -lc {shlex.quote(remote)}")
    sys.exit(subprocess.run(command).returncode)


if __name__ == "__main__":
    main()
