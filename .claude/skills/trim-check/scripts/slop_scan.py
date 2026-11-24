#!/usr/bin/env python3
"""Flag padding in text and code that was just written.

usage: slop_scan.py [paths...] [--all] [--strict]
With no paths it scans the lines added in `git diff HEAD` plus untracked files. --all scans every tracked
text file. It reports leads, a person decides. Exit status is 0 unless --strict is given and something was found.
"""

import argparse
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

TEXT = {".md", ".py", ".sh", ".yml", ".yaml", ".xml", ".xacro", ".cpp", ".hpp", ".cmake", ".txt", ".msg"}
SKIP_PARTS = {"third_party", "build", "install", "log", ".git", "meshes", "trim-check"}
FILLER = re.compile(
    r"\b(robust|seamless(ly)?|comprehensive|leverag\w+|utili[sz]e[sd]?|streamlin\w+|holistic|crucial|"
    r"cutting-edge|best practices?|delve|powerful|it is important to note|note that|in order to|"
    r"ensures? that|out of the box|state of the art|plays? a (key|vital) role)\b",
    re.I,
)
HISTORY = re.compile(
    r"\b(previously|used to|no longer|was changed|were changed|earlier version|old code|old version|"
    r"the previous implementation|now (uses|reads|returns|takes))\b",
    re.I,
)
EMOJI = re.compile("[\U0001F300-\U0001FAFF☀-➿⭐✅❌]")
BOILER = re.compile(r"^\s*#+\s*(overview|introduction|table of contents|getting started|about)\s*$", re.I)
TODO = re.compile(r"\b(TODO|FIXME|XXX|HACK)\b")
COMMENT = re.compile(r"^\s*(#|//|<!--|\*)")


def added_lines():
    """Map path -> list of (line number, text) for lines added since HEAD, plus untracked files."""
    out = defaultdict(list)
    diff = subprocess.run(["git", "diff", "-U0", "HEAD"], capture_output=True, text=True).stdout
    path, n = None, 0
    for line in diff.splitlines():
        if line.startswith("+++ b/"):
            path = line[6:]
        elif line.startswith("@@"):
            n = int(re.search(r"\+(\d+)", line).group(1)) - 1
        elif line.startswith("+") and not line.startswith("+++"):
            n += 1
            out[path].append((n, line[1:]))
    new = subprocess.run(["git", "ls-files", "--others", "--exclude-standard"], capture_output=True, text=True)
    for p in new.stdout.split():
        out[p] = list(enumerate(read(p), 1))
    return out


def read(p):
    try:
        return Path(p).read_text(errors="replace").splitlines()
    except OSError:
        return []


def wanted(p):
    path = Path(p)
    return path.suffix in TEXT and not (set(path.parts) & SKIP_PARTS)


def scan(path, lines):
    found = []
    is_md = path.endswith(".md")
    run = 0
    for n, text in lines:
        if COMMENT.match(text) and not is_md:
            run += 1
            if run == 9:
                found.append((n, "long comment block: say it in a sentence or move it to docs"))
        else:
            run = 0
        if "—" in text or ("–" in text and is_md):
            found.append((n, "dash used as punctuation, use a comma or a full stop"))
        if FILLER.search(text):
            found.append((n, f"filler wording: {FILLER.search(text).group(0)!r}"))
        if (COMMENT.match(text) or is_md) and HISTORY.search(text):
            found.append((n, "describes history, that belongs in the commit message"))
        if EMOJI.search(text) and path != "CONTRIBUTING.md":
            found.append((n, "emoji in a file, only commit subjects use them"))
        if is_md and BOILER.match(text):
            found.append((n, "boilerplate heading"))
        if TODO.search(text):
            found.append((n, "TODO left in"))
    if is_md and sum(1 for _, t in lines if re.match(r"^\s*[-*] \*\*[^*]+:?\*\*", t)) > 6:
        found.append((0, "many bold-label bullets, write it as plain sentences or a table"))
    return found


def duplicates(files):
    """Long lines that appear in more than one file."""
    seen = defaultdict(set)
    for p, lines in files.items():
        for _, text in lines:
            t = text.strip()
            if len(t) >= 80 and not t.startswith(("```", "|", "<", "http")):
                seen[t].add(p)
    return {t: sorted(ps) for t, ps in seen.items() if len(ps) > 1}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="*")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--strict", action="store_true")
    a = ap.parse_args()
    if a.paths:
        files = {p: list(enumerate(read(p), 1)) for p in a.paths}
    elif a.all:
        tracked = subprocess.run(["git", "ls-files"], capture_output=True, text=True).stdout.split()
        files = {p: list(enumerate(read(p), 1)) for p in tracked}
    else:
        files = added_lines()
    files = {p: l for p, l in files.items() if p and wanted(p)}
    total = 0
    for p in sorted(files):
        for n, why in scan(p, files[p]):
            total += 1
            print(f"{p}:{n}: {why}")
    for text, ps in duplicates(files).items():
        total += 1
        print(f"repeated in {', '.join(ps)}: {text[:90]}")
    print(f"slop_scan: {len(files)} files, {total} findings")
    return 1 if a.strict and total else 0


if __name__ == "__main__":
    sys.exit(main())
