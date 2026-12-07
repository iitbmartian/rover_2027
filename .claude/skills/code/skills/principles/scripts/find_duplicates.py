#!/usr/bin/env python3
"""Find duplicated code across directories using only the standard library.

usage: find_duplicates.py <dir> [<dir> ...] [--min-lines 8] [--ext py,cpp,hpp,h,c,cs,yaml,msg]
                          [--similar 0.8]
Reports three things:
  1. byte-identical files
  2. files with the same name in different places that are mostly the same
  3. repeated blocks of at least --min-lines normalized lines, in one or several files
Blank lines and comment-only lines are ignored, so reformatting does not hide a copy.
Vendored and build folders are skipped, and so are the package files that are alike by design.
Matches are leads. Read both sides before merging.
"""

import argparse
import difflib
import hashlib
import sys
from collections import defaultdict
from pathlib import Path

SKIP = {".git", "build", "install", "log", "__pycache__", "node_modules", ".pytest_cache"}
SKIP |= {"third_party", "gz_ros2_control", "Library"}  # vendored
TEMPLATE = {"setup.py", "setup.cfg", "package.xml"}  # alike by design in every package
COMMENT = ("#", "//", "*", "/*")
BOILERPLATE_CAP = 25  # a block seen in more places than this is licence text or similar


def collect(dirs, exts):
    for d in dirs:
        root = Path(d).resolve()
        for p in sorted(root.rglob("*")):
            wanted = p.suffix.lstrip(".") in exts and p.name not in TEMPLATE
            if wanted and p.is_file() and not (set(p.parts) & SKIP):
                yield root, p


def normalize(path):
    out = []
    for i, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
        s = " ".join(line.split())
        if not s or s.startswith(COMMENT):
            continue
        out.append((i, s))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--min-lines", type=int, default=8)
    ap.add_argument("--ext", default="py,cpp,hpp,h,c,cs,ino,yaml,msg,srv,action,launch,xml")
    ap.add_argument("--similar", type=float, default=0.8)
    a = ap.parse_args()
    exts = set(a.ext.split(","))
    items = list(collect(a.dirs, exts))
    if not items:
        sys.exit("no files found")

    def label(root, p):
        return f"{root.name}/{p.relative_to(root).as_posix()}"

    print(
        f"# Duplication scan\n\n{len(items)} files from {len(a.dirs)} director"
        f"{'y' if len(a.dirs) == 1 else 'ies'}, window {a.min_lines} lines.\n"
    )

    # 1. identical files
    by_hash = defaultdict(list)
    for root, p in items:
        if p.stat().st_size > 0 and p.name != "__init__.py":
            by_hash[hashlib.sha256(p.read_bytes()).hexdigest()].append(label(root, p))
    ident = [v for v in by_hash.values() if len(v) > 1]
    print(f"## Identical files ({len(ident)} groups)\n")
    for g in ident:
        print("- " + "  =  ".join(f"`{x}`" for x in g))
    print()

    # 2. same name, mostly the same
    by_name = defaultdict(list)
    for root, p in items:
        if p.name != "__init__.py":
            by_name[p.name].append((root, p))
    print(f"## Same file name, similar content (ratio of {a.similar} or more, not identical)\n")
    found = 0
    for name, group in sorted(by_name.items()):
        for i in range(len(group)):
            for j in range(i + 1, len(group)):
                (r1, p1), (r2, p2) = group[i], group[j]
                l1 = [s for _, s in normalize(p1)]
                l2 = [s for _, s in normalize(p2)]
                if l1 == l2 or not l1 or not l2:
                    continue
                ratio = difflib.SequenceMatcher(None, l1, l2, autojunk=False).ratio()
                if ratio >= a.similar:
                    found += 1
                    print(f"- `{label(r1, p1)}` and `{label(r2, p2)}`: {ratio:.0%} the same")
    if not found:
        print("none")
    print()

    # 3. repeated blocks
    k = a.min_lines
    files = {}
    windows = defaultdict(list)
    for root, p in items:
        norm = normalize(p)
        files[(root, p)] = norm
        for idx in range(len(norm) - k + 1):
            key = hashlib.md5("\n".join(s for _, s in norm[idx : idx + k]).encode()).hexdigest()
            windows[key].append((root, p, idx))
    diag = defaultdict(set)
    for locs in windows.values():
        if len(locs) < 2 or len(locs) > BOILERPLATE_CAP:
            continue
        for x in range(len(locs)):
            for y in range(x + 1, len(locs)):
                (r1, p1, i1), (r2, p2, i2) = locs[x], locs[y]
                if p1 == p2 and abs(i1 - i2) < k:
                    continue  # overlapping with itself
                diag[(r1, p1, r2, p2, i1 - i2)].add(i1)
    blocks = []
    for (r1, p1, r2, p2, off), starts in diag.items():
        run = sorted(starts)
        s = prev = run[0]
        for v in run[1:] + [None]:
            if v is None or v != prev + 1:
                n1, n2 = files[(r1, p1)], files[(r2, p2)]
                length = prev - s + k
                blocks.append(
                    (
                        length,
                        r1,
                        p1,
                        n1[s][0],
                        n1[prev + k - 1][0],
                        r2,
                        p2,
                        n2[s - off][0],
                        n2[prev - off + k - 1][0],
                    )
                )
                if v is not None:
                    s = v
            if v is not None:
                prev = v
    blocks.sort(key=lambda b: -b[0])
    print(f"## Repeated blocks of {k} or more lines ({len(blocks)})\n")
    seen = set()
    shown = 0
    for length, r1, p1, a1, b1, r2, p2, a2, b2 in blocks:
        key = (p1, a1, p2, a2)
        if key in seen:
            continue
        seen.add(key)
        print(f"- {length} lines: `{label(r1, p1)}:{a1}-{b1}`  ~  `{label(r2, p2)}:{a2}-{b2}`")
        shown += 1
        if shown >= 60:
            print(f"- ... {len(blocks) - shown} more, narrow the directories or raise --min-lines")
            break
    if not blocks:
        print("none")


if __name__ == "__main__":
    main()
