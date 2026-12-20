#!/usr/bin/env python3
"""Copy this checkout to the Pi and rebuild only the packages that changed.

    tools/pi/sync.py            # copy, then build what changed
    tools/pi/sync.py --dry-run  # show what would be copied and built
    tools/pi/sync.py --all      # copy, then build everything
    tools/pi/sync.py --yes      # without the question
    tools/pi/sync.py --force    # also while rover programs run from that folder

It lists what it would copy, replace and delete there, and asks first: others use that computer too.
A folder that holds something else than this repository is refused, and so is one that rover
programs run from: their files would change under them. `rover sync` runs this script.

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
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(1, str(ROOT / "tools"))

from code_sync.packages import Build, PackagePlan  # noqa: E402
from connect.far_programs import running_from  # noqa: E402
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
REFUSED = ("", "~", "~/", "/", ".")  # --delete would empty the home folder or the disk
NO_SUCH, OURS, OTHER = "missing", "repository", "something else"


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


def folder_holds(target, folder):
    """What is in the folder there: NO_SUCH (or empty), OURS or OTHER. Stops when SSH fails."""
    there = SshCommand.folder(folder)
    script = (
        f'if [ -z "$(ls -A {there} 2>/dev/null)" ]; then echo {shlex.quote(NO_SUCH)}; '
        f"elif [ -f {there}/tools/rover ]; then echo {shlex.quote(OURS)}; "
        f"else echo {shlex.quote(OTHER)}; fi"
    )
    command = SshCommand(target, ask=True).run(script)
    done = subprocess.run(command, stdout=subprocess.PIPE, text=True)
    if done.returncode:
        sys.exit("the computer does not answer: rover connect")
    return done.stdout.strip()


def checked_folder(target, folder):
    """What is in the folder there; stops for one that this must not touch."""
    if folder.strip() in REFUSED:
        sys.exit(f"{folder!r} is no folder of its own: name one with rover connect --setup")
    holds = folder_holds(target, folder)
    if holds == OTHER:
        sys.exit(f"{folder} holds something else than this repository: nothing is copied")
    return holds


def refuse_while_running(args):
    """Names the rover programs that run from the folder there; only a preview goes on."""
    try:
        running = running_from(args.pi, args.dir)
    except ComputersError as error:
        sys.exit(f"{error}: nothing is copied")
    if running:
        print(f"running from that folder: {', '.join(running)}", flush=True)
        if not args.dry_run:
            sys.exit("nothing is copied: stop them with rover down, or use --force")


def agreed(changes, folder, ask=input):
    """The person lets this change the files there. Without a terminal nobody can."""
    counts = {kind: sum(k == kind for k, _ in changes) for kind in ("new", "changed", "deleted")}
    question = (
        f"copy {counts['new']} new files to {folder}, replace {counts['changed']} "
        f"and delete {counts['deleted']}? [y/N] "
    )
    try:
        return ask(question).strip().lower() in ("y", "yes")
    except EOFError:
        print("\nno terminal to ask in: use --yes")
        return False


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--computer", default="pi", help="its name in computers.yaml")
    parser.add_argument("--yes", action="store_true", help="do not ask")
    parser.add_argument("--force", action="store_true", help="also while rover programs run there")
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
        args.pi = args.pi or computers.reach(args.computer).target
        args.dir = args.dir or computers.checkout_on(args.computer)
    except ComputersError as error:
        sys.exit(str(error))
    holds = checked_folder(args.pi, args.dir)
    print(f"to {args.dir} on {args.computer}", flush=True)

    changes = rsync(args.pi, args.dir, dry_run=True)
    for kind, path in changes:
        print(f"{kind:8} {path}")
    print(f"{len(changes)} files {'would change' if args.dry_run else 'differ'}", flush=True)
    if changes and not args.force:
        refuse_while_running(args)
    if changes and not args.dry_run:
        # a first copy replaces nothing
        if holds == OURS and not args.yes and not agreed(changes, args.dir):
            sys.exit("nothing is copied")
        changes = rsync(args.pi, args.dir, dry_run=False)
        print(f"{len(changes)} files copied", flush=True)

    build = Build(every=True) if args.all else PackagePlan(ROOT).build(changes)
    if args.no_build or not build:
        print("build skipped" if build else "nothing to build")
        return
    print(f"build: {build.told}")
    if args.dry_run:
        return
    remote = build.script(SshCommand.folder(args.dir))
    command = SshCommand(args.pi, ask=True).run(f"bash -lc {shlex.quote(remote)}")
    sys.exit(subprocess.run(command).returncode)


if __name__ == "__main__":
    main()
