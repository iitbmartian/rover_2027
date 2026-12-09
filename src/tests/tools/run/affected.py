#!/usr/bin/env python3
"""Select what a change has to test, and print it as key=value lines for the workflow.

usage: affected.py [base-ref]

Compares HEAD with base-ref. Without a base-ref (a push to main, a weekly or a manual run)
everything is selected.

| Changed | Selected |
|---|---|
| docs/, any *.md, .claude/skills/, issue templates | nothing |
| src/<path>/<package> | the package, its dependents, and the suites that read any of them |
| src/tests/<layer>/<path>/<package> | that suite, and the suites that read the package |
| src/tests/ros2/system/<name> | as a change of the suite of rover_bringup, which launches it |
| firmware/<chip>/<board>, src/tests/ros2/firmware/<board>, config/<board>.yaml | that board |
| a ROS YAML file or driver folder that a board's board.yaml names | that board |
| the CAN codec and driver (rover_can), shared firmware files | every board |
| anything else: root files, .github, docker, deps, tools, shared test code, unknown paths | all |

Output: packages (all, the changed packages, or empty), names (suites to run, empty with all),
compare (packages whose coverage is compared with main), boards (all, or the boards), chips
(the chips of those boards, empty when there is no board to test), and build and ignore (the
packages a narrowed run builds and leaves out, see build_scope.py; empty: build everything).
"""

import ast
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lint"))
import dep_lint  # noqa: E402
from build_scope import BuildScope  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "support" / "boards"))
from board_tests.manifest import Catalogue  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
LAYERS = ("unit", "ros2", "sim")
CODEC = "rover_can"


@dataclass(frozen=True)
class Selection:
    packages: str = ""
    names: list = field(default_factory=list)
    compare: list = field(default_factory=list)
    boards: object = field(default_factory=list)
    build: list = field(default_factory=list)
    ignore: list = field(default_factory=list)

    def lines(self, root):
        catalogue = Catalogue.of_repository(root)
        names = catalogue.names() if self.boards == "all" else self.boards
        boards = self.boards if self.boards == "all" else " ".join(self.boards)
        return [
            f"packages={self.packages}",
            f"names={' '.join(self.names)}",
            f"compare={' '.join(self.compare)}",
            f"boards={boards}",
            f"chips={' '.join(catalogue.chips(names))}",
            f"build={' '.join(self.build)}",
            f"ignore={' '.join(self.ignore)}",
        ]


ALL = Selection(packages="all", boards="all")
# folders at the repository root that hold the data of one package: folder -> package
DATA_OWNERS = {"configs": "rover_configs"}


def source_packages(root):
    """{name: (folder relative to the root, names its package.xml lists)} of the packages."""
    found = {}
    for name, (group, folder) in dep_lint.load_packages(root).items():
        if group != "tests":
            relative = PurePosixPath(folder.relative_to(root).as_posix())
            found[name] = (relative, dep_lint.manifest(folder))
    return found


def _strings_and_imports(path):
    tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    found = dep_lint.python_uses(path)
    found |= {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant)}
    return {v for v in found if isinstance(v, str)}


def suite_reads(root, packages):
    """{package: names its test suites import or name, through the shared fakes too}."""
    tests = root / "src" / "tests"
    fakes = {p.stem: _strings_and_imports(p) for p in tests.glob("support/fakes/*.py")}
    reads = {}
    for name, (folder, _) in packages.items():
        found = set()
        for layer in LAYERS:
            inside = folder.parts[1:]
            for path in (tests / layer / Path(*inside)).rglob("*"):
                if path.suffix == ".py":
                    found |= _strings_and_imports(path)
                elif path.suffix == ".cpp":
                    found |= dep_lint.source_uses(path)
        todo = [f for f in found if f in fakes]
        while todo:
            more = fakes[todo.pop()] - found
            found |= more
            todo += [f for f in more if f in fakes]
        reads[name] = found
    return reads


def dependents(changed, packages):
    found = set(changed)
    while True:
        more = {n for n, (_, deps) in packages.items() if deps & found} - found
        if not more:
            return found
        found |= more


def _is_text(path):
    return (
        path.suffix == ".md"
        or path.parts[0] == "docs"
        or path.parts[:2] in ((".claude", "skills"), (".github", "ISSUE_TEMPLATE"))
    )


def _owner(path, packages):
    return next((n for n, (folder, _) in packages.items() if folder in path.parents), None)


def classify(path, packages, boards):
    """(kind, name) of one changed file: nothing, package, suite, board, boards or all."""
    parts = path.parts
    if _is_text(path):
        return "nothing", None
    if parts[0] == "firmware":
        board = parts[2] if len(parts) > 3 else None
        return ("board", board) if board else ("boards", None)
    if parts[:4] == ("src", "tests", "ros2", "system") and len(parts) > 5:
        # the suite runs when its launch package is selected (run_layer.system_suites)
        return ("suite", "rover_bringup") if "rover_bringup" in packages else ("all", None)
    if parts[:2] == ("src", "tests") and len(parts) > 4 and parts[2] in LAYERS:
        if parts[2:4] == ("ros2", "firmware"):
            return "board", parts[4]
        name = _owner(PurePosixPath("src", *parts[3:]), packages)
        return ("suite", name) if name else ("all", None)
    if parts[0] in DATA_OWNERS and DATA_OWNERS[parts[0]] in packages:
        return "package", DATA_OWNERS[parts[0]]  # YAML data of a package that lives at the root
    owner = _owner(path, packages)
    return ("package", owner) if owner else ("all", None)


def _boards_of(path, owner, boards):
    """Boards a change inside a ROS package reaches: the codec, or the board's own YAML."""
    if owner == CODEC:
        return set(boards)
    return {path.stem} & set(boards) if path.suffix == ".yaml" else set()


def _boards_naming(catalogue, path):
    """Boards whose board.yaml names this file, or a driver folder that holds it."""
    found = set()
    for board in map(catalogue.load, catalogue.folders()):
        inside = any(PurePosixPath(d) in path.parents for d in board.drivers)
        if inside or path.as_posix() in board.ros_files():
            found.add(board.name)
    return found


def select(root, files):
    """files are paths relative to the root, or None for a run that covers everything."""
    if files is None:
        return ALL
    catalogue = Catalogue.of_repository(root)
    packages, boards = source_packages(root), catalogue.names()
    changed, suites, chosen = set(), set(), set()
    for path in map(PurePosixPath, files):
        kind, name = classify(path, packages, boards)
        if kind == "all":
            return ALL
        if kind != "nothing":
            chosen |= _boards_naming(catalogue, path)
        if kind == "package":
            changed.add(name)
            chosen |= _boards_of(path, name, boards)
        elif kind == "suite":
            suites.add(name)
        elif kind == "board":
            chosen.add(name)
        elif kind == "boards":
            chosen |= set(boards)
    run = dependents(changed, packages) | suites
    reads = suite_reads(root, packages) if run else {}
    readers = {n for n, found in reads.items() if found & run}
    # a number is comparable when every suite that can run the package's code is selected
    alone = {n for n in suites if dependents({n}, packages) == {n}}
    names = sorted(run | readers)
    build, ignore = BuildScope(root).of(names) if names else ([], [])
    return Selection(
        build=build,
        ignore=ignore,
        packages=" ".join(sorted(changed | suites)),
        names=names,
        compare=sorted(dependents(changed, packages) | alone),
        boards=sorted(chosen & set(boards)),
    )


def changed_files(base):
    out = subprocess.run(
        ["git", "diff", "--name-only", "--no-renames", f"{base}...HEAD"],
        cwd=REPO,
        capture_output=True,
        text=True,
        check=True,
    )
    return [line for line in out.stdout.splitlines() if line]


def main():
    base = sys.argv[1] if len(sys.argv) > 1 else ""
    print("\n".join(select(REPO, changed_files(base) if base else None).lines(REPO)))


if __name__ == "__main__":
    main()
