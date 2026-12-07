#!/usr/bin/env python3
"""Lint ROS 2 .msg, .srv and .action files against the ros2:interfaces rules.

usage: lint_msgs.py [dir_or_file ...]     default: the current folder
Checks: CamelCase file name, snake_case field names, a comment explaining the file, units in
comments for numeric fields that look physical, no field named like a type, header on stateful
messages, no very wide messages. Prints findings and exits 1 if any are errors. Standard library only.
"""

import re
import sys
from pathlib import Path

NAME = re.compile(r"^[A-Z][A-Za-z0-9]*$")
FIELD = re.compile(r"^\s*([\w/\[\]<=>0-9]+)\s+([A-Za-z_]\w*)\s*(?:=\s*[^#]+)?(?:#.*)?$")
PHYSICAL = re.compile(
    r"(?i)(speed|velocity|angle|position|distance|torque|current|voltage|temp|rate|"
    r"pwm|ticks|duration|timeout|accel|force|pressure)"
)
STATE_HINT = re.compile(r"(?i)(state|status|telemetry|encoder|data|feedback|reading)$")
MAX_FIELDS = 15


def lint(path):
    out = []
    stem = path.stem
    if not NAME.match(stem):
        out.append(("error", 1, f"file name `{stem}` should be CamelCase"))
    lines = path.read_text().splitlines()
    sections = [[]]
    all_types = set()
    for line in lines:
        if line.strip() == "---":
            sections.append([])
        else:
            sections[-1].append(line)
    first_comment = next((l for l in lines if l.strip()), "")
    if not first_comment.lstrip().startswith("#"):
        out.append(("warn", 1, "no leading comment saying what the message is for"))
    for sec in sections:
        fields = []
        for i, line in enumerate(sec):
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            m = FIELD.match(line)
            if not m:
                out.append(("warn", 0, f"could not parse line: {s[:60]}"))
                continue
            typ, name = m.groups()
            if "=" in s.split("#")[0] and name.isupper():
                continue  # constant
            fields.append((typ, name, line))
            all_types.add(typ)
            if not re.match(r"^[a-z][a-z0-9_]*$", name):
                out.append(("error", 0, f"field `{name}` should be snake_case"))
            if (
                typ
                in {
                    "float32",
                    "float64",
                    "int8",
                    "int16",
                    "int32",
                    "uint8",
                    "uint16",
                    "uint32",
                    "float32[]",
                    "float64[]",
                }
                and PHYSICAL.search(name)
                and "#" not in line
            ):
                out.append(("warn", 0, f"field `{name}` looks physical, say its unit in a comment"))
            if typ.lower() == name.lower():
                out.append(("warn", 0, f"field `{name}` is named like its type"))
        if len(fields) > MAX_FIELDS:
            out.append(("warn", 0, f"{len(fields)} fields, split it (interface segregation)"))
    if (
        path.suffix == ".msg"
        and STATE_HINT.search(stem)
        and not all_types & {"std_msgs/Header", "Header"}
    ):
        out.append(("warn", 0, "looks like state or telemetry but has no std_msgs/Header"))
    return out


def main():
    paths = []
    for arg in sys.argv[1:] or ["."]:
        p = Path(arg)
        if p.is_dir():
            paths += [x for x in sorted(p.rglob("*")) if x.suffix in {".msg", ".srv", ".action"}]
        elif p.is_file():
            paths.append(p)
    errors = 0
    for p in paths:
        for level, line, text in lint(p):
            errors += level == "error"
            print(f"{level}: {p}: {text}")
    print(f"lint_msgs: {len(paths)} files, {errors} errors")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
