#!/usr/bin/env python3
"""Render every Mermaid diagram in the given files and report the ones that fail.

usage: render_check.py FILE... [--png] [--out DIR] [--mmdc PATH]
FILE is Markdown (every ```mermaid fence), a `.mmd` file, or `-` for Markdown on standard input.
Needs mermaid-cli: --mmdc, $MMDC, `mmdc` on PATH, or `npm install --prefix ~/.cache/mermaid-cli
@mermaid-js/mermaid-cli`. Uses $CHROME or an installed Chrome, Chromium or Edge when one is found.
Exit status: 0 all render, 1 a diagram fails or none is found, 2 mermaid-cli is missing.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

FENCE = re.compile(r"^(?P<indent>[ \t>]*)(?P<mark>`{3,}|~{3,})\s*mermaid\s*$")
# Syntax that renders here and can fail or be ignored on GitHub.
GITHUB_LEADS = (
    (re.compile(r"^\s*click\s"), "click is restricted on GitHub, put the link in the text"),
    (re.compile(r"\bfa[bsr]?:fa-"), "icon fonts are missing on GitHub, use words"),
    (re.compile(r"\belk\b"), "the ELK layout is missing on GitHub, use the default"),
    (re.compile(r"%%\{\s*init|^\s*theme:"), "a fixed theme can be unreadable in dark mode"),
    (re.compile(r"@\{"), "new shape syntax, check GitHub's version with an `info` block"),
)
BROWSERS = (
    "C:/Program Files/Google/Chrome/Application/chrome.exe",
    "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
)


@dataclass(frozen=True)
class Diagram:
    """One diagram and where it starts.

    Example: ``Diagram("README.md", 12, "flowchart TD\\n  a --> b").leads()`` returns ``[]``.
    """

    source: str
    line: int  # line of the first diagram line in the source file
    text: str

    def leads(self):
        """GitHub warnings as ``(line number, message)``."""
        found = []
        for offset, line in enumerate(self.text.splitlines()):
            found += [(self.line + offset, why) for pattern, why in GITHUB_LEADS if pattern.search(line)]
        return found


class Document:
    """The diagrams of one file.

    Example: ``Document.read("README.md").diagrams()`` returns a list of ``Diagram``.
    """

    def __init__(self, name, text):
        self.name = name
        self.text = text

    @classmethod
    def read(cls, path):
        """Load a file, or standard input for ``-``."""
        if path == "-":
            return cls("<stdin>", sys.stdin.buffer.read().decode("utf-8-sig", errors="replace"))
        return cls(path, Path(path).read_text(encoding="utf-8-sig"))

    def diagrams(self):
        """Every Mermaid diagram, in file order. An unclosed fence runs to the end of the file."""
        if self.name.endswith(".mmd"):
            return [Diagram(self.name, 1, self.text)]
        found, body, opening, start = [], [], None, 0
        for number, line in enumerate(self.text.splitlines(), 1):
            if opening is None:
                opening = FENCE.match(line)
                start, body = number + 1, []
            elif line[len(opening["indent"]):].strip().startswith(opening["mark"]):
                found.append(Diagram(self.name, start, "\n".join(body)))
                opening = None
            else:
                body.append(line[len(opening["indent"]):])
        if opening is not None:
            found.append(Diagram(self.name, start, "\n".join(body)))
        return found


class Renderer:
    """mermaid-cli with an output folder.

    Example: ``Renderer(Renderer.find(None), Path("out"), "svg").render(diagram, "readme-1")``
    returns ``""`` on success and the parser's message on failure.
    """

    def __init__(self, command, out, kind):
        self.command = command
        self.out = out
        self.kind = kind
        self.config = self._browser_config()

    @staticmethod
    def find(given):
        """Path of ``mmdc``, or None."""
        local = Path.home() / ".cache/mermaid-cli/node_modules/.bin"
        for candidate in (given, os.environ.get("MMDC"), "mmdc"):
            if candidate and shutil.which(candidate):
                return shutil.which(candidate)
        return shutil.which("mmdc", path=str(local))

    def _browser_config(self):
        """Puppeteer settings file for an installed browser, or None for Puppeteer's own."""
        names = ("google-chrome", "chromium", "chromium-browser")
        candidates = [os.environ.get("CHROME"), *BROWSERS, *map(shutil.which, names)]
        settings = {}
        browser = next((c for c in candidates if c and Path(c).is_file()), None)
        if browser:
            settings["executablePath"] = browser
        if hasattr(os, "geteuid") and os.geteuid() == 0:
            settings["args"] = ["--no-sandbox"]  # Chrome refuses to start as root with its sandbox
        if not settings:
            return None
        path = self.out / "puppeteer.json"
        path.write_text(json.dumps(settings), encoding="utf-8")
        return path

    def render(self, diagram, stem):
        source = self.out / f"{stem}.mmd"
        target = self.out / f"{stem}.{self.kind}"
        source.write_text(diagram.text + "\n", encoding="utf-8")
        target.unlink(missing_ok=True)
        args = [self.command, "-i", str(source), "-o", str(target), "-b", "white"]
        if self.config:
            args += ["-p", str(self.config)]
        run = subprocess.run(args, capture_output=True, text=True, encoding="utf-8", errors="replace",
                             timeout=120)
        if run.returncode == 0 and target.is_file():
            return ""
        lines = [line for line in (run.stderr or run.stdout).splitlines() if line.strip()]
        return "\n".join([line for line in lines if "://" not in line][:6])  # drop stack frames


def main():
    """Command line entry of render_check.py."""
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--png", action="store_true", help="write PNG images to look at")
    ap.add_argument("--out", help="keep the images in this folder")
    ap.add_argument("--mmdc", help="path of the mermaid-cli program")
    args = ap.parse_args()
    command = Renderer.find(args.mmdc)
    if command is None:
        print("render_check: mermaid-cli is missing, so the diagrams are unchecked. See --help.")
        return 2
    with tempfile.TemporaryDirectory() as scratch:
        out = Path(args.out or scratch)
        out.mkdir(parents=True, exist_ok=True)
        renderer = Renderer(command, out, "png" if args.png else "svg")
        total = failed = 0
        for name in args.files:
            for index, diagram in enumerate(Document.read(name).diagrams(), 1):
                total += 1
                for line, why in diagram.leads():
                    print(f"{diagram.source}:{line}: lead: {why}")
                error = renderer.render(diagram, f"{Path(diagram.source).stem.strip('<>')}-{index}")
                if error:
                    failed += 1
                    print(f"{diagram.source}:{diagram.line}: FAILED, diagram {index}\n{error}")
    print(f"render_check: {total} diagrams, {failed} failed")
    return 1 if failed or not total else 0


if __name__ == "__main__":
    sys.exit(main())
