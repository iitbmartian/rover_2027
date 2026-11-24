#!/usr/bin/env python3
"""Inventory a ROS 2 source package: structure, dependencies, topics, parameters, smells.

usage: scan_package.py <package_dir> [--max-lines N]
Prints a markdown report. Standard library only, so it runs anywhere.
Findings are leads for a human or model to confirm, not verdicts.
"""

import argparse
import ast
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict
from pathlib import Path

SKIP_DIRS = {".git", "build", "install", "log", "__pycache__", ".pytest_cache", "node_modules"}
JUNK_SUFFIX = {".pyc", ".pyo", ".so", ".o", ".a", ".log", ".bag", ".db3", ".swp"}
LINT_TESTS = {"test_copyright.py", "test_flake8.py", "test_pep257.py"}
STDLIB = set(sys.stdlib_module_names)
TOOLING = {
    "pytest",
    "setuptools",
    "launch",
    "launch_ros",
    "ament_index_python",
}  # runtime or test only

PY_ENDPOINT = re.compile(
    r"(create_publisher|create_subscription|create_service|create_client|ActionServer|ActionClient)"
    r"\(\s*([\w.]+)\s*,\s*(?:f?['\"]([^'\"]+)['\"])?"
)
CPP_ENDPOINT = re.compile(
    r"(create_publisher|create_subscription|create_service|create_client)\s*<\s*([\w:]+)\s*>"
    r"\(\s*\"([^\"]+)\""
)
PARAM = re.compile(r"declare_parameter\(\s*f?['\"]([\w./]+)['\"](?:\s*,\s*([^\n]+))?")
SMELLS = {
    "device path": re.compile(r"['\"]/dev/[\w/]+['\"]"),
    "can interface": re.compile(r"['\"](?:v?can\d+)['\"]"),
    "ip address": re.compile(r"\b\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}\b"),
    "absolute home path": re.compile(r"['\"]/home/\w+[^'\"]*['\"]"),
    "absolute topic name": re.compile(r"(?:publisher|subscription|service|client)\([^)]*['\"]/\w+"),
    "frame name literal": re.compile(
        r"['\"](base_link|base_footprint|odom|map|camera_link|lidar_link|imu_link)['\"]"
    ),
    "credential-like": re.compile(
        r"(?i)(password|passwd|ssid|api_key|token)\s*[=:]\s*['\"][^'\"]+"
    ),
}
TODO = re.compile(r"\b(TODO|FIXME|HACK|XXX)\b")


def walk(root):
    for p in sorted(root.rglob("*")):
        if p.is_file() and not (set(p.relative_to(root).parts) & SKIP_DIRS):
            yield p


def read(p):
    try:
        return p.read_text(errors="replace")
    except OSError:
        return ""


def package_xml(root):
    out = {}
    for x in root.rglob("package.xml"):
        if set(x.relative_to(root).parts) & SKIP_DIRS:
            continue
        r = ET.parse(x).getroot()
        deps = set()
        for tag in ("depend", "build_depend", "exec_depend", "buildtool_depend", "test_depend"):
            deps |= {d.text.strip() for d in r.findall(tag) if d.text}
        bt = r.find("export/build_type")
        out[str(x.relative_to(root))] = (
            r.findtext("name", "").strip(),
            bt.text.strip() if bt is not None else "ament_cmake",
            deps,
        )
    return out


def py_info(path):
    """Return (imports, long_funcs, classes) for one python file."""
    try:
        tree = ast.parse(read(path))
    except SyntaxError:
        return set(), [], []
    imports, long_funcs, classes = set(), [], []
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            imports |= {a.name.split(".")[0] for a in n.names}
        elif isinstance(n, ast.ImportFrom) and n.module and n.level == 0:
            imports.add(n.module.split(".")[0])
        elif isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
            length = (n.end_lineno or n.lineno) - n.lineno + 1
            if length > 60:
                long_funcs.append((n.name, n.lineno, length))
        elif isinstance(n, ast.ClassDef):
            methods = sum(isinstance(b, (ast.FunctionDef, ast.AsyncFunctionDef)) for b in n.body)
            classes.append((n.name, n.lineno, methods))
    return imports, long_funcs, classes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("package_dir")
    ap.add_argument("--max-lines", type=int, default=400, help="flag files longer than this")
    a = ap.parse_args()
    root = Path(a.package_dir).resolve()
    if not root.is_dir():
        sys.exit(f"not a directory: {root}")
    files = list(walk(root))
    print(f"# Inventory: {root.name}\n\nPath scanned: `{root}`\n")

    kinds = Counter(p.suffix or p.name for p in files)
    print(
        f"## Files\n\n{len(files)} files. By type: "
        + ", ".join(f"{k} {v}" for k, v in kinds.most_common(10))
        + "\n"
    )
    junk = [p for p in files if p.suffix in JUNK_SUFFIX]
    if junk:
        print(f"Generated or junk files that should not be ported ({len(junk)}):")
        for p in junk[:15]:
            print(f"- `{p.relative_to(root)}`")
        print()
    big = [
        (p, sum(1 for _ in read(p).splitlines()))
        for p in files
        if p.suffix in {".py", ".cpp", ".hpp", ".h", ".c"}
    ]
    big = [(p, n) for p, n in big if n > a.max_lines]
    if big:
        print(f"Large source files (over {a.max_lines} lines):")
        for p, n in sorted(big, key=lambda x: -x[1]):
            print(f"- `{p.relative_to(root)}` {n} lines")
        print()

    pkgs = package_xml(root)
    print("## Declared packages and dependencies\n")
    if not pkgs:
        print("No package.xml found. Not a ROS package, or a plain folder of scripts.\n")
    declared = set()
    for rel, (name, bt, deps) in pkgs.items():
        declared |= deps
        print(
            f"- `{rel}`: **{name}**, build type {bt}, {len(deps)} dependencies: "
            + ", ".join(sorted(deps))
        )
    print()

    py_files = [p for p in files if p.suffix == ".py"]
    local_mods = {p.stem for p in py_files} | {d.name for d in root.rglob("*") if d.is_dir()}
    third = defaultdict(set)
    long_funcs, classes = [], []
    for p in py_files:
        imps, lf, cl = py_info(p)
        for m in imps:
            if (
                m not in STDLIB
                and m not in local_mods
                and m not in TOOLING
                and not m.startswith("_")
            ):
                third[m].add(str(p.relative_to(root)))
        long_funcs += [(p, *f) for f in lf]
        classes += [(p, *c) for c in cl]
    own = {n for n, _, _ in pkgs.values()}
    print("## Python imports from other packages\n")
    print("Imported but not declared in package.xml (candidates for missing dependencies):\n")
    undeclared = {m: f for m, f in third.items() if m not in declared and m not in own}
    for m, f in sorted(undeclared.items()):
        print(f"- `{m}` used in {len(f)} file(s), e.g. `{sorted(f)[0]}`")
    if not undeclared:
        print("- none")
    print("\nDeclared in package.xml but never imported (candidates for removal, or C++ only):\n")
    unused = sorted(
        d for d in declared if d not in third and not d.startswith(("ament_", "python3-", "rosidl"))
    )
    print("- " + (", ".join(f"`{d}`" for d in unused) if unused else "none") + "\n")

    print("## Interfaces: topics, services, actions\n")
    rows = []
    for p in files:
        if p.suffix == ".py":
            for m in PY_ENDPOINT.finditer(read(p)):
                rows.append((m.group(1), m.group(2), m.group(3) or "(dynamic)", p))
        elif p.suffix in {".cpp", ".hpp", ".cc"}:
            for m in CPP_ENDPOINT.finditer(read(p)):
                rows.append((m.group(1), m.group(2), m.group(3), p))
    if rows:
        print("| Kind | Type | Name | File |\n|---|---|---|---|")
        for k, t, n, p in rows:
            print(f"| {k} | `{t}` | `{n}` | `{p.relative_to(root)}` |")
    else:
        print("none found by pattern, check launch files and C++ components by hand")
    print()
    msgs = [p for p in files if p.suffix in {".msg", ".srv", ".action"}]
    if msgs:
        print(
            "Interface definitions in this package: "
            + ", ".join(f"`{p.name}`" for p in msgs)
            + "\n"
        )

    print("## Parameters (declared in code)\n")
    prm = [
        (m.group(1), (m.group(2) or "").strip(), p)
        for p in files
        if p.suffix in {".py", ".cpp", ".hpp"}
        for m in PARAM.finditer(read(p))
    ]
    if prm:
        print("| Name | Default | File |\n|---|---|---|")
        for n, d, p in prm:
            d = d.rstrip(") ").strip()
            print(f"| `{n}` | `{d[:50]}` | `{p.relative_to(root)}` |")
    else:
        print("none")
    print()

    print("## Hardcoded values and smells\n")
    hits = defaultdict(list)
    for p in files:
        if p.suffix in {
            ".py",
            ".cpp",
            ".hpp",
            ".c",
            ".h",
            ".launch",
            ".yaml",
            ".ino",
        } or p.name.endswith(".launch.py"):
            for i, line in enumerate(read(p).splitlines(), 1):
                for label, rx in SMELLS.items():
                    if rx.search(line):
                        hits[label].append(f"`{p.relative_to(root)}:{i}` {line.strip()[:90]}")
    for label, items in hits.items():
        print(f"**{label}** ({len(items)}):")
        for it in items[:8]:
            print(f"- {it}")
        if len(items) > 8:
            print(f"- ... {len(items) - 8} more")
        print()
    if not hits:
        print("none found\n")

    print("## Structure smells\n")
    if long_funcs:
        print("Functions over 60 lines:")
        for p, n, ln, length in sorted(long_funcs, key=lambda x: -x[3])[:10]:
            print(f"- `{p.relative_to(root)}:{ln}` `{n}` {length} lines")
        print()
    wide = [(p, n, ln, m) for p, n, ln, m in classes if m >= 15]
    if wide:
        print("Classes with 15 or more methods (possible several responsibilities):")
        for p, n, ln, m in sorted(wide, key=lambda x: -x[3]):
            print(f"- `{p.relative_to(root)}:{ln}` `{n}` {m} methods")
        print()
    todos = [
        (p, i, l.strip())
        for p in files
        if p.suffix in {".py", ".cpp", ".hpp", ".c", ".h", ".yaml"}
        for i, l in enumerate(read(p).splitlines(), 1)
        if TODO.search(l)
    ]
    print(f"TODO, FIXME, HACK, XXX markers: {len(todos)}")
    for p, i, l in todos[:10]:
        print(f"- `{p.relative_to(root)}:{i}` {l[:90]}")
    print()

    print("## Tests\n")
    tests = [
        p
        for p in files
        if p.name.startswith("test_")
        or p.name.endswith("_test.py")
        or p.name.startswith("test_")
        or "gtest" in read(p)[:2000]
    ]
    real = [p for p in tests if p.name not in LINT_TESTS]
    print(
        f"{len(tests)} test files, {len(real)} beyond the generated lint boilerplate "
        f"({', '.join(sorted(LINT_TESTS))})."
    )
    for p in real:
        print(f"- `{p.relative_to(root)}`")
    if not real:
        print("No real tests. Characterization tests are needed before refactoring.")
    print()

    print("## Entry points\n")
    for p in files:
        if p.name == "setup.py":
            for m in re.finditer(r"['\"]([\w-]+)\s*=\s*([\w.]+:\w+)['\"]", read(p)):
                print(f"- console script `{m.group(1)}` -> `{m.group(2)}`")
        if p.name == "CMakeLists.txt":
            for m in re.finditer(r"add_executable\(\s*(\w+)", read(p)):
                print(f"- C++ executable `{m.group(1)}`")
    launch = [p for p in files if p.name.endswith((".launch.py", ".launch.xml", ".launch"))]
    for p in launch:
        print(f"- launch file `{p.relative_to(root)}`")


if __name__ == "__main__":
    main()
