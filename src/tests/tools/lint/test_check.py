#!/usr/bin/env python3
"""Fail if a package lacks the tests that its contents call for.

The tests of src/<path>/<name> live in src/tests/<layer>/<path>/<name>, with the layers unit,
ros2 and sim; those of a package at the repository root (configs) in
src/tests/<layer>/<folder>, and those of src/tests/support/<name>
in src/tests/<layer>/support/<name>. Every package needs a suite, listed as a test_depend in
rover_tests/package.xml.
  contract.yaml           a test that calls contract_problems
  launch/**/*.launch.py   per file: a test file that names it
  parameter files         per file: a test file that names it, and a test calling unknown_parameters
  every test_*.py         a layer marker that belongs to its folder
  ros2/system/<name>      an expectations.yaml that lists existing packages
  a suite CMakeLists.txt  a COLCON_IGNORE next to it
A test file in a folder that no layer runs fails.
A call counts when a test function reaches it. A file counts as named when its name is a string in
the package's own tests, or in a test that also names the package.
test_check_allow.yaml holds the exceptions: packages (name: reason) and files (paths still
without a test). An entry that is no longer needed fails.
"""

import ast
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import firmware_check
import yaml

sys.path.append(str(Path(__file__).resolve().parents[1] / "run"))
import run_layer  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
ALLOW = Path(__file__).with_name("test_check_allow.yaml")
LAYERS = {"unit": {"unit"}, "ros2": {"ros", "rostest"}, "sim": {"sim"}}
# folders of a layer that hold no package suite
NOT_MIRRORED = {"system", "firmware", "checks"}
ROOT_PACKAGES = ("configs",)  # packages outside src, at the repository root
HELPERS = "rover_test_utils"
CONTAINER = "rover_tests"
MARKER = re.compile(r"pytest\.mark\.(unit|ros|rostest|sim)\b")


def packages(root):
    found = {}
    rooted = [root / folder / "package.xml" for folder in ROOT_PACKAGES]
    for xml in sorted((root / "src").glob("**/package.xml")) + [x for x in rooted if x.is_file()]:
        pkg = xml.parent
        if (pkg / "COLCON_IGNORE").exists() or "third_party" in pkg.parts:
            continue
        found[ET.parse(xml).getroot().findtext("name").strip()] = pkg
    return found


def test_files(folder):
    if not folder.is_dir():
        return []
    return [
        p
        for p in sorted(folder.rglob("*"))
        if p.suffix in (".py", ".cpp") and p.name != "conftest.py" and "__pycache__" not in p.parts
    ]


def _name(node):
    return node.id if isinstance(node, ast.Name) else getattr(node, "attr", None)


def _functions(tree):
    found = {}
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            found.setdefault(node.name, []).append(node)
    return found


def _reached_calls(functions):
    """Names called from a test, or from a function of this file that a test reaches."""
    todo = [n for n in functions if n.startswith("test_") or n == "generate_test_description"]
    reached, calls = set(), set()
    while todo:
        name = todo.pop()
        if name in reached:
            continue
        reached.add(name)
        for function in functions.get(name, []):
            todo += [a.arg for a in function.args.args if a.arg in functions]  # fixtures
            for node in ast.walk(function):
                if isinstance(node, ast.Call):
                    calls.add(_name(node.func))
                if _name(node) in functions:
                    todo.append(_name(node))
    return calls


def facts(path):
    """(names called from a test, strings in the file) of one Python test file."""
    tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    docs = {id(n.value) for n in ast.walk(tree) if isinstance(n, ast.Expr)}
    strings = [
        n.value
        for n in ast.walk(tree)
        if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs
    ]
    return _reached_calls(_functions(tree)), strings


def named(file_name, package, own, others):
    """Whether a test names the file: its own suite, or another that names the package too."""
    pattern = re.compile(rf"(^|[/ :=]){re.escape(file_name)}$")

    def names_it(strings):
        return any(pattern.search(s) for s in strings)

    return any(names_it(s) for _, s in own) or any(names_it(s) and package in s for _, s in others)


def required_files(pkg):
    launches = sorted(pkg.glob("launch/**/*.launch.py"))
    configs = [
        c
        for c in sorted(pkg.glob("config/**/*.yaml"))
        if "ros__parameters" in c.read_text(encoding="utf-8", errors="replace")
    ]
    return launches, configs


def content_problems(root, name, pkg, own, others):
    """(package level problems, {file path: problem}) of one package."""
    found, files = [], {}
    calls = set().union(set(), *(c for c, _ in own))
    if (pkg / "contract.yaml").exists() and "contract_problems" not in calls:
        found.append("has a contract.yaml but no test calls contract_problems")
    launches, configs = required_files(pkg)
    if configs and "unknown_parameters" not in calls:
        found.append("has parameter files but no test calls unknown_parameters")
    for path in launches + configs:
        if not named(path.name, name, own, others):
            where = path.relative_to(root).as_posix()
            files[where] = f"{path.relative_to(pkg).as_posix()} has no test that names it"
    return found, files


def unmarked_description(text):
    """A launch test is collected from generate_test_description alone: a module level mark is
    lost on it, and `pytest -m rostest` then runs nothing."""
    for node in ast.parse(text).body:
        if getattr(node, "name", None) == "generate_test_description":
            return not any("mark.rostest" in ast.unparse(d) for d in node.decorator_list)
    return False


def marker_problems(layer, files, base):
    found = []
    for f in files:
        if f.suffix != ".py" or not f.name.startswith("test_"):
            continue
        text = f.read_text(encoding="utf-8")
        marks = set(MARKER.findall(text))
        if "generate_test_description" in text:
            marks.add("rostest")
        where = f.relative_to(base).as_posix()
        if unmarked_description(text):
            found.append(f"{where}: generate_test_description needs @pytest.mark.rostest")
        if not marks:
            found.append(f"{where} has no layer marker (unit, ros, rostest or sim)")
        for mark in sorted(marks - LAYERS.get(layer, marks)):
            home = next(folder for folder, m in LAYERS.items() if mark in m)
            found.append(f"{where} is marked {mark}, it belongs in src/tests/{home}")
    return found


def mirror(root, pkg):
    """The path of a package's suites below src/tests/<layer>."""
    bases = (root / "src" / "tests", root / "src")
    base = next((b for b in bases if b in pkg.parents), root)
    return pkg.relative_to(base)


def suites(root, pkg):
    rel = mirror(root, pkg)
    return {layer: root / "src" / "tests" / layer / rel for layer in LAYERS}


def helper_problems(root, pkg):
    files = test_files(pkg / "test")
    if not files:
        return ["has no tests"]
    found = marker_problems(None, files, root)
    setup = pkg / "setup.py"
    if setup.exists() and "tests_require" not in setup.read_text():
        found.append('setup.py has no tests_require=["pytest"], so colcon runs no tests')
    return found


def layout_problems(root, pkgs):
    tests = root / "src" / "tests"
    found = [
        f"{cmake.parent.relative_to(root).as_posix()} has a CMakeLists.txt and no COLCON_IGNORE"
        for layer in LAYERS
        for cmake in sorted((tests / layer).rglob("CMakeLists.txt"))
        if not (cmake.parent / "COLCON_IGNORE").exists()
    ]
    mirrored = {mirror(root, p) for p in pkgs.values()}
    for layer in LAYERS:
        folders = {f.parent.relative_to(tests / layer) for f in test_files(tests / layer)}
        for rel in sorted(folders):
            if not rel.parts or rel.parts[0] in NOT_MIRRORED:
                continue
            if not mirrored & {rel, *rel.parents}:
                where = rel.as_posix()
                found.append(f"src/tests/{layer}/{where} has no package src/{where}")
    return found


def unrun_problems(root):
    """Test files outside every folder the runners take: run_layer.py, and board_runner.py."""
    found = []
    for layer in LAYERS:
        top = root / "src" / "tests" / layer
        runs = set(run_layer.suites(layer, root).values())
        if layer == "ros2":
            runs |= {top / "system", top / "firmware"}
        for file in test_files(top):
            if file.name.startswith("test_") and not runs & set(file.parents):
                found.append(f"{file.relative_to(root).as_posix()}: no layer runs it")
    return found


def package_problems(root, name, pkg, every, listed):
    """(package level problems, {file path: problem}) of one package with its suites."""
    folders = suites(root, pkg)
    files = [f for folder in folders.values() for f in test_files(folder)]
    if not files:
        where = mirror(root, pkg).as_posix()
        return [f"has no tests, expected them in src/tests/<layer>/{where}"], {}
    own = [every[f] for f in files if f in every]
    others = [v for f, v in every.items() if f not in files]
    found, missing = content_problems(root, name, pkg, own, others)
    for layer, folder in folders.items():
        found += marker_problems(layer, test_files(folder), root)
    if name not in listed:
        found.append(f"is missing as a test_depend in {CONTAINER}/package.xml")
    return found, missing


def system_problems(root, pkgs):
    """The suites of src/tests/ros2/system: expectations with known packages, and markers."""
    found = []
    for suite in sorted((root / "src" / "tests" / "ros2" / "system").glob("*")):
        if not suite.is_dir() or not test_files(suite):
            continue
        where = suite.relative_to(root).as_posix()
        found += marker_problems("ros2", test_files(suite), root)
        file = suite / "expectations.yaml"
        if not file.is_file():
            found.append(f"{where} has no expectations.yaml")
            continue
        listed = (yaml.safe_load(file.read_text(encoding="utf-8")) or {}).get("packages") or []
        if not listed:
            found.append(f"{where}/expectations.yaml lists no packages, nothing selects it")
        found += [f"{where}: unknown package {p}" for p in listed if p not in pkgs]
    return found


def problems(root, allow):
    pkgs = packages(root)
    runner = ET.parse(pkgs[CONTAINER] / "package.xml").getroot()
    listed = {d.text.strip() for d in runner.findall("test_depend")}
    skipped = allow.get("packages") or {}
    allowed = set(allow.get("files") or [])
    every = {p: facts(p) for p in test_files(root / "src" / "tests") if p.suffix == ".py"}
    errors, needed = [], set()
    for name, pkg in pkgs.items():
        if name in skipped or name == CONTAINER:
            continue
        if name == HELPERS:
            found, missing = helper_problems(root, pkg), {}
        else:
            found, missing = package_problems(root, name, pkg, every, listed)
        needed |= set(missing)
        found += [text for path, text in missing.items() if path not in allowed]
        errors += [f"{name}: {p}" for p in found]
    errors += [f"allow entry {p} is no longer needed, remove it" for p in sorted(allowed - needed)]
    errors += layout_problems(root, pkgs) + unrun_problems(root)
    errors += firmware_check.problems(root)
    for suite in sorted((root / "src" / "tests" / "ros2" / "firmware").glob("*")):
        errors += marker_problems("ros2", test_files(suite), root)
    return errors + system_problems(root, pkgs)


def main():
    allow = (yaml.safe_load(ALLOW.read_text()) if ALLOW.exists() else None) or {}
    errors = problems(REPO, allow)
    for e in errors:
        print("test_check:", e)
    print(f"test_check: checked {len(packages(REPO))} packages, {len(errors)} problems")
    if errors:
        print(
            "fix: add what is named above in src/tests/<layer>/<path of the package>/. "
            "See src/tests/README.md"
        )
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
