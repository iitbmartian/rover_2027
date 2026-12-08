#!/usr/bin/env python3
"""Fail if what a package really uses disagrees with its package.xml or with the layering rules.

Read from the sources: Python imports, C++ includes, find_package in CMakeLists.txt, and package
names given to launch actions and share lookups. Each name must be in package.xml. The tests of a
package may use what its package.xml or rover_tests/package.xml lists.
A package's group is its first folder under src, at whatever depth the package sits.
Layers: every group may depend on the base groups interfaces, common and configs, on the shared
packages of SHARED, and on its own group. A package at the repository root (configs) is the group of
its folder. bringup and tests may depend on anything.
dep_lint_allow.yaml holds the exceptions: layering and undeclared, each "package: [name, ...]".
An entry of undeclared that is no longer needed fails.
"""

import ast
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
ALLOW = Path(__file__).with_name("dep_lint_allow.yaml")
BASE_GROUPS = {"interfaces", "common", "configs"}
ROOT_PACKAGES = ("configs",)  # packages outside src, at the repository root
# packages outside the base groups that every group may use
SHARED = {"rover_drive_kinematics", "rover_drive_adapter"}
FREE = {"bringup", "tests"}
TAGS = [
    "depend",
    "build_depend",
    "exec_depend",
    "build_export_depend",
    "buildtool_depend",
    "test_depend",
]
# a name in the code -> the keys of package.xml that provide it
KEYS = {
    "yaml": ["python3-yaml"],
    "numpy": ["python3-numpy"],
    "pytest": ["python3-pytest"],
    "scipy": ["python3-scipy"],
    "serial": ["python3-serial"],
    "cv2": ["python3-opencv", "cv_bridge"],
    "PyQt5": ["python_qt_binding", "python3-pyqt5"],
    "tf2_ros": ["tf2_ros", "tf2_ros_py"],
    "yaml-cpp": ["yaml-cpp", "yaml_cpp_vendor"],
    "gtest": ["ament_cmake_gtest", "gtest"],
    "gmock": ["ament_cmake_gmock", "gmock"],
    "Eigen3": ["eigen"],
    "Eigen": ["eigen"],
}
# build tool modules and the folders of system headers
NOT_A_PACKAGE = {"setuptools", "sys", "linux", "net", "netinet", "arpa", "bits", "asm"} | {
    "Threads",
    "PkgConfig",
    "Python3",
}
INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^/">]+)/', re.MULTILINE)
FIND = re.compile(r"^\s*find_package\(\s*([\w-]+)", re.MULTILINE)
SHARE_CALLS = {"get_package_share_directory", "get_package_prefix"} | {
    "FindPackageShare",
    "FindPackagePrefix",
}
NODE_CALLS = {"Node", "LifecycleNode", "ComposableNode"} | {
    "ComposableNodeContainer",
    "LifecycleComposableNodeContainer",
}


def load_packages(root):
    """{name: (group, folder)} of every package under src, skipping third_party, and at the root."""
    src = root / "src"
    found = {}
    for xml in sorted(src.glob("*/**/package.xml")):
        group = xml.relative_to(src).parts[0]
        if group != "third_party" and not (xml.parent / "COLCON_IGNORE").exists():
            found[ET.parse(xml).getroot().findtext("name").strip()] = (group, xml.parent)
    for folder in ROOT_PACKAGES:
        xml = root / folder / "package.xml"
        if xml.is_file():
            found[ET.parse(xml).getroot().findtext("name").strip()] = (folder, xml.parent)
    return found


def mirror(root, folder):
    """The path of a package's suites below src/tests/<layer>: below src, or below the root."""
    return folder.relative_to(root / "src" if root / "src" in folder.parents else root)


def manifest(folder):
    root = ET.parse(folder / "package.xml").getroot()
    return {d.text.strip() for tag in TAGS for d in root.findall(tag)}


def _literal_packages(call):
    """Package names written as strings in a launch action or a share lookup."""
    name = getattr(call.func, "id", getattr(call.func, "attr", None))
    values = [call.args[0]] if name in SHARE_CALLS and call.args else []
    if name in NODE_CALLS:
        values = [k.value for k in call.keywords if k.arg == "package"]
    return {v.value for v in values if isinstance(v, ast.Constant)}


def python_uses(path):
    """Names of packages one Python file imports or looks up."""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    except SyntaxError:
        return set()
    found = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            found |= {a.name.split(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and not node.level:
            found.add(node.module.split(".")[0])
        elif isinstance(node, ast.Call):
            found |= _literal_packages(node)
    return found - set(sys.stdlib_module_names) - NOT_A_PACKAGE


def launch_names(folder, pkgs):
    """Workspace packages written as strings in launch files, also when a helper passes them on."""
    found = set()
    for path in folder.rglob("*.launch.py"):
        tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
        strings = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant)]
        found |= {s for s in strings if s in pkgs}
    return found


def source_uses(path):
    if path.suffix == ".py" and path.name != "setup.py":
        return python_uses(path)
    if path.name == "CMakeLists.txt":
        return set(FIND.findall(path.read_text(errors="replace"))) - NOT_A_PACKAGE
    if path.suffix in (".cpp", ".cc", ".hpp", ".h"):
        return set(INCLUDE.findall(path.read_text(errors="replace"))) - NOT_A_PACKAGE
    return set()


def folder_uses(folder):
    """What the files of a folder use, without the modules the folder itself holds."""
    # a folder with a manifest of its own, or hidden from colcon, is not this package's code
    apart = [m.parent for name in ("package.xml", "COLCON_IGNORE") for m in folder.rglob(name)]
    apart = {d for d in apart if d != folder}
    files = [p for p in folder.rglob("*") if p.is_file() and "__pycache__" not in p.parts]
    files = [p for p in files if not apart & set(p.parents)]
    own = {p.stem for p in files if p.suffix == ".py"}
    own |= {p.parent.name for p in files if p.name == "__init__.py"}
    own |= {p.name for p in folder.glob("include/*")}
    return set().union(set(), *(source_uses(p) for p in files)) - own


def units(root, pkgs):
    """(label, group, allow key, uses, declared) of every package and of the tests of each."""
    src = root / "src"
    for name, (group, folder) in pkgs.items():
        uses = folder_uses(folder) | launch_names(folder, pkgs)
        yield name, group, name, uses, manifest(folder) | {name}
    runner = pkgs.get("rover_tests")
    if runner is None:
        return
    shared = manifest(runner[1]) | {"rover_tests"}
    fakes = {p.stem for p in (src / "tests" / "support" / "fakes").glob("*.py")}
    # the board test framework is a test helper on the pytest path, like the fakes
    fakes |= {p.parent.name for p in (src / "tests" / "support" / "boards").glob("*/__init__.py")}
    for name, (group, folder) in pkgs.items():
        if group == "tests":
            continue
        rel = mirror(root, folder).as_posix()
        suites = [src / "tests" / layer / rel for layer in ("unit", "ros2", "sim")]
        uses = set().union(set(), *(folder_uses(s) for s in suites if s.is_dir()))
        # test modules import one another across the layers of one package
        local = {p.stem for s in suites for p in s.rglob("*.py")}
        declared = shared | manifest(folder) | {name}
        yield f"tests of {name}", "tests", f"tests:{name}", uses - fakes - local, declared


def provided(use, declared):
    return any(key in declared for key in KEYS.get(use, [use]))


def layer_ok(pkgs, group, dep):
    dep_group = pkgs[dep][0]
    return dep_group == group or dep_group in BASE_GROUPS or dep in SHARED


def layer_problems(pkgs, key, group, used, declared, allowed):
    found = []
    for dep in sorted((used | declared) & set(pkgs) - {key}):
        if not layer_ok(pkgs, group, dep) and dep not in allowed:
            how = "depends on" if dep in declared else "uses"
            found.append(f"{key} ({group}) {how} {dep} ({pkgs[dep][0]}), not allowed")
    return found


def problems(root, allow):
    pkgs = load_packages(root)
    layering = allow.get("layering") or {}
    undeclared = allow.get("undeclared") or {}
    errors, needed = [], set()
    for label, group, key, uses, declared in units(root, pkgs):
        for use in sorted(uses):
            if provided(use, declared):
                continue
            needed.add((key, use))
            if use not in (undeclared.get(key) or []):
                errors.append(f"{label} uses {use}, which package.xml does not list")
        if group not in FREE:
            allowed = layering.get(key) or []
            errors += layer_problems(pkgs, key, group, uses, declared, allowed)
    stale = {(k, u) for k, uses in undeclared.items() for u in uses} - needed
    errors += [f"allow entry {k}: {u} is no longer needed, remove it" for k, u in sorted(stale)]
    return errors


def main():
    allow = (yaml.safe_load(ALLOW.read_text()) if ALLOW.exists() else None) or {}
    errors = problems(REPO, allow)
    for e in errors:
        print("dep_lint:", e)
    print(f"dep_lint: checked {len(load_packages(REPO))} packages, {len(errors)} violations")
    if errors:
        print(
            "fix: list the name in package.xml, or drop the use. What two groups share goes to "
            "src/common or src/interfaces. See docs/structure/layout.md"
        )
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
