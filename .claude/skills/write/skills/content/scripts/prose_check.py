#!/usr/bin/env python3
"""Report leads on prose that was just written.

usage: prose_check.py [paths... | -] [--all]
With no paths it checks the lines added in `git diff HEAD` plus untracked files. Paths may be files or folders,
`-` reads standard input as Markdown, --all checks every tracked file. A person judges each lead, and the exit
status is always 0.
"""

import argparse
import ast
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

HASH = {".py", ".sh", ".yml", ".yaml", ".cmake", ".txt", ".msg", ".srv", ".action"}
SLASH = {".c", ".h", ".cpp", ".hpp", ".cs"}
MARKUP = {".xml", ".xacro"}
TEXT = HASH | SLASH | MARKUP | {".md"}
SKIP_PARTS = {"third_party", "build", "install", "log", ".git", "meshes", "old", "__pycache__"}
# These files quote the wording the checks look for.
SKIP_FILES = ("content/references/rewrites.md", "content/scripts/prose_check.py")

MAX_SENTENCE = 30  # words
MAX_CELL = 30  # words
MAX_DOCSTRING = 5  # lines

PROSE_CHECKS = [
    ("negation, state what is true or what to do",
     re.compile(r"\b(not|no|never|nothing|none|nobody|nowhere|neither|nor|cannot|without|\w+n[’']t)\b", re.I)),
    ("contrast, state the one that holds", re.compile(r"\b(rather than|instead of|unlike|as opposed to)\b", re.I)),
    ("request trace, write the fact and its reason",
     re.compile(r"\b(as requested|as discussed|as agreed|decided|approved|per your|per the request|you asked|"
                r"to be confirmed|on hold)\b", re.I)),
    ("filler wording",
     re.compile(r"\b(robust|seamless(ly)?|comprehensive|leverag\w+|utili[sz]e[sd]?|streamlin\w+|holistic|crucial|"
                r"cutting-edge|best practices?|delve|powerful|it is important to note|note that|in order to|"
                r"ensures? that|out of the box|state of the art|plays? a (key|vital) role)\b", re.I)),
    ("history, that belongs in the commit message",
     re.compile(r"\b(previously|formerly|used to|no longer|was changed|were changed|earlier version|old code|"
                r"old version|the previous implementation|now (uses|reads|returns|takes))\b", re.I)),
]
EMOJI = re.compile("[\U0001F300-\U0001FAFF☀-➿⭐✅❌]")
BOILER = re.compile(r"^\s*#+\s*(overview|introduction|table of contents|getting started|about)\s*$", re.I)
TODO = re.compile(r"\b(TODO|FIXME|XXX|HACK)\b")
CODE_SPAN = re.compile(r"`[^`]*`")
QUOTED = re.compile(r'"[^"]*"|“[^”]*”')


def git(*args):
    """Output of a git command, or None when git or the repository is missing."""
    try:
        run = subprocess.run(["git", "-c", "core.quotepath=off", *args], capture_output=True, text=True,
                             encoding="utf-8", errors="replace")
    except OSError:
        return None
    return run.stdout if run.returncode == 0 else None


def read(p):
    try:
        return Path(p).read_text(encoding="utf-8-sig", errors="replace").splitlines()
    except OSError:
        print(f"{p}: unreadable, skipped")
        return []


def wanted(p):
    path = Path(p)
    if path.suffix not in TEXT or set(path.parts) & SKIP_PARTS:
        return False
    return not path.resolve().as_posix().endswith(SKIP_FILES)


def added_lines():
    """Map path -> set of added line numbers (None: the whole file), or None outside a repository."""
    root = git("rev-parse", "--show-toplevel")
    if root is None:
        return None
    root = Path(root.strip())
    diff = git("-C", str(root), "diff", "-U0", "--no-ext-diff", "--src-prefix=a/", "--dst-prefix=b/", "HEAD")
    new = git("-C", str(root), "ls-files", "--others", "--exclude-standard")
    if diff is None or new is None:
        return None
    out, path, n = {}, None, 0
    for line in diff.splitlines():
        if line.startswith("diff --git"):
            path = None
        elif path is None and line.startswith("+++ b/"):
            path = str(root / line[6:].rstrip("\t"))
        elif line.startswith("@@"):
            n = int(re.search(r"\+(\d+)", line).group(1))
        elif path and line.startswith("+"):
            out.setdefault(path, set()).add(n)
            n += 1
    out.update({str(root / p): None for p in new.splitlines()})
    return out


def docstrings(lines):
    """(first line, last line) of every docstring in Python source."""
    try:
        tree = ast.parse("\n".join(lines))
    except (SyntaxError, ValueError):
        return []
    spans = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and node.body:
            first = node.body[0]
            if (isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant)
                    and isinstance(first.value.value, str)):
                spans.append((first.lineno, first.end_lineno))
    return spans


def prose_lines(suffix, lines):
    """Map line number -> prose on that line: Markdown text, comments and docstrings."""
    out = {}
    if suffix == ".md":
        fence = False
        front = bool(lines) and lines[0] == "---"
        for n, text in enumerate(lines, 1):
            if front:
                front = n == 1 or text != "---"
                if text.startswith("description:"):
                    out[n] = text[len("description:"):]
            elif text.lstrip(" >").startswith(("```", "~~~")):
                fence = not fence
            elif not fence:
                out[n] = text
    elif suffix in SLASH or suffix in MARKUP:
        opening, closing = ("/*", "*/") if suffix in SLASH else ("<!--", "-->")
        inside = False
        for n, text in enumerate(lines, 1):
            if inside:
                body, end, _ = text.partition(closing)
                out[n] = body.strip().lstrip("*")
                inside = not end
                continue
            pattern = re.escape(opening) + (r"|(?<![:\w/])//" if suffix in SLASH else "")
            m = re.search(pattern, text)
            if m:
                body = text[m.end():]
                if m.group(0) == opening:
                    body, end, _ = body.partition(closing)
                    inside = not end
                out[n] = body.lstrip("/*!<")
    else:
        for n, text in enumerate(lines, 1):
            m = re.search(r"(^|\s)#(?!!)(.*)", text)
            if m:
                out[n] = m.group(2)
        if suffix == ".py":
            for first, last in docstrings(lines):
                for n in range(first, last + 1):
                    out[n] = lines[n - 1].strip().strip("rRuU").strip("\"'")
    return out


def blocks(prose):
    """Group prose into paragraphs, list items, headings and table rows: lists of (line number, text)."""
    block, last = [], 0
    for n, text in sorted(prose.items()):
        t = text.strip().lstrip(">").strip()
        alone = t.startswith(("#", "|"))
        if block and (n != last + 1 or not t or alone or re.match(r"([-*+]|\d+\.)\s", t)):
            yield block
            block = []
        last = n
        if alone:
            yield [(n, t)]
        elif t:
            block.append((n, t))
    if block:
        yield block


def sentences(block):
    """Yield (set of line numbers, sentence)."""
    words, nums = [], []
    for n, text in block:
        for word in CODE_SPAN.sub("`x`", text).split():
            words.append(word)
            nums.append(n)
    start = 0
    for i, word in enumerate(words):
        if i == len(words) - 1 or word.rstrip("\"')*_").endswith((".", "!", "?")) and word not in ("e.g.", "i.e."):
            yield set(nums[start:i + 1]), " ".join(words[start:i + 1])
            start = i + 1


def count(text):
    return sum(1 for w in text.split() if re.search(r"\w", w))


def scan(name, suffix, lines, selected):
    """Findings as (line number, message). `selected` limits them to those lines, None means all."""
    found = []

    def add(nums, why):
        nums = set(nums)
        if selected is None or nums & selected:
            found.append((min(nums if selected is None else nums & selected), why))

    is_md = suffix == ".md"
    prose = prose_lines(suffix, lines)
    for block in blocks(prose):
        if block[0][1].startswith("|"):
            n, row = block[0]
            for cell in re.split(r"(?<!\\)\|", CODE_SPAN.sub("x", row)):
                if count(cell) > MAX_CELL:
                    add([n], f"table cell of {count(cell)} words, move detail below the table")
        for nums, sentence in sentences(block):
            plain = QUOTED.sub('"x"', sentence.replace("`x`", "x"))
            for why, pattern in PROSE_CHECKS:
                m = pattern.search(plain)
                if m:
                    add(nums, f"{why}: {m.group(0)!r}")
            if not sentence.startswith("|") and count(sentence) > MAX_SENTENCE:
                add(nums, f"sentence of {count(sentence)} words, split it")

    run = 0
    for n, text in enumerate(lines, 1):
        in_prose = n in prose
        bare = CODE_SPAN.sub("x", prose.get(n, ""))
        comment = not is_md and re.match(r"\s*(#|//|/\*|<!--|\*\s)", text)
        run = run + 1 if comment else 0
        if run == 9:
            add(range(n - 8, n + 1), "long comment block: say it in a sentence or move it to docs")
        if "—" in text or (in_prose and "–" in text) or re.search(r"(?<=\w)[,.)]? -- (?=\w)", bare):
            # a lone `--` between words also separates command arguments, so code is left out
            add([n], "dash used as punctuation, use a comma or a full stop")
        # commit subjects carry a gitmoji, CONTRIBUTING.md lists them
        if EMOJI.search(bare if is_md else text) and not (name == "<stdin>" and n == 1) \
                and Path(name).name != "CONTRIBUTING.md":
            add([n], "emoji, only commit subjects use them")
        if is_md and in_prose and BOILER.match(text):
            add([n], "boilerplate heading")
        if TODO.search(prose.get(n, "")):
            add([n], "TODO left in")

    if suffix == ".py":
        for first, last in docstrings(lines):
            if last - first + 1 > MAX_DOCSTRING:
                add(range(first, last + 1), f"docstring of {last - first + 1} lines, budget {MAX_DOCSTRING}")
    if is_md:
        if sum(1 for t in prose.values() if re.match(r"\s*[-*] \*\*[^*]+\*\*", t)) > 6:
            found.append((0, "many bold-label bullets, write sentences or a table"))
        path = Path(name)
        budget = {"README.md": 100, "SKILL.md": 150}.get(path.name, 120 if "docs" in path.parts else None)
        if budget and len(lines) > budget:
            found.append((0, f"{len(lines)} lines, budget {budget}"))
    return found


def duplicates(files):
    """Long checked lines that appear in more than one file."""
    seen = defaultdict(set)
    for name, (lines, selected) in files.items():
        for n, text in enumerate(lines, 1):
            t = text.strip()
            if (selected is None or n in selected) and len(t) >= 80 and not t.startswith(("```", "|", "<", "http")):
                seen[t].add(name)
    return {t: sorted(names) for t, names in seen.items() if len(names) > 1}


def collect(args):
    """Map name -> (lines, selected line numbers)."""
    if args.paths == ["-"]:
        text = sys.stdin.buffer.read().decode("utf-8-sig", errors="replace")
        return {"<stdin>": (text.splitlines(), None)}
    if args.paths:
        picked = {}
        for p in map(Path, args.paths):
            if not p.exists():
                print(f"{p}: missing, skipped")
            for f in sorted(p.rglob("*")) if p.is_dir() else [p]:
                if f.is_file():
                    picked[str(f)] = None
    elif args.all:
        tracked = git("ls-files")
        picked = None if tracked is None else dict.fromkeys(tracked.splitlines())
    else:
        picked = added_lines()
    if picked is None:
        print("prose_check: git found no repository here, pass paths")
        return {}
    return {p: (read(p), selected) for p, selected in picked.items() if wanted(p)}


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="*")
    ap.add_argument("--all", action="store_true")
    args, unknown = ap.parse_known_args()
    if unknown:
        print(f"prose_check: ignored {' '.join(unknown)}")
    files = collect(args)
    total = 0
    for name in sorted(files):
        lines, selected = files[name]
        suffix = ".md" if name == "<stdin>" else Path(name).suffix
        for n, why in sorted(scan(name, suffix, lines, selected)):
            total += 1
            print(f"{name}:{n}: {why}")
    for text, names in duplicates(files).items():
        total += 1
        print(f"repeated in {', '.join(names)}: {text[:90]}")
    print(f"prose_check: {len(files)} files, {total} leads")


if __name__ == "__main__":
    main()
