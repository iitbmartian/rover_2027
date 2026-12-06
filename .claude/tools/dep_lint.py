#!/usr/bin/env python3
"""Fail if a package depends on something the layering rules forbid.

Layers: the interfaces group is the base, apart from rover_dashboard, which is an application. Other
groups may depend on the base and on packages in their own group, never on another group.
bringup, tests and localisation_testing may depend on anything. Exceptions go in
.claude/tools/dep_lint_allow.yaml as "package: [dependency, ...]" and need a reason in the PR.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
BASE_GROUP = "interfaces"
NOT_BASE = {"rover_dashboard"}
FREE = {"bringup", "tests"}
FREE_PACKAGES = {"localisation_testing"}  # tests, they live next to the packages they test
TAGS = ["depend", "build_depend", "exec_depend", "build_export_depend", "test_depend"]


def load_packages():
    """Return {name: group} for every package.xml under src, skipping third_party."""
    found = {}
    for xml in SRC.glob("*/**/package.xml"):
        rel = xml.relative_to(SRC)
        group = rel.parts[0]
        if group == "third_party":
            continue
        found[ET.parse(xml).getroot().findtext("name").strip()] = (group, xml)
    return found


def main():
    allow_file = REPO / ".claude" / "tools" / "dep_lint_allow.yaml"
    allow = yaml.safe_load(allow_file.read_text()) if allow_file.exists() else {}
    allow = allow or {}
    pkgs = load_packages()
    errors = []
    for name, (group, xml) in pkgs.items():
        if group in FREE or name in FREE_PACKAGES:
            continue
        root = ET.parse(xml).getroot()
        deps = {d.text.strip() for tag in TAGS for d in root.findall(tag)}
        for dep in sorted(deps & set(pkgs)):
            dep_group = pkgs[dep][0]
            ok = (
                (dep_group == BASE_GROUP and dep not in NOT_BASE)
                or dep_group == group
                or dep in allow.get(name, [])
            )
            if not ok:
                errors.append(f"{name} ({group}) depends on {dep} ({dep_group}), not allowed")
    for e in errors:
        print("dep_lint:", e)
    print(f"dep_lint: checked {len(pkgs)} packages, {len(errors)} violations")
    if errors:
        print(
            "fix: move what two groups share to src/interfaces, or drop the dependency. "
            "See docs/structure/layout.md"
        )
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
