#!/usr/bin/env python3
"""Draw the coloured SVG diagrams of the repository from their `*.flow.yaml` sources.

usage: draw.py [FILE.flow.yaml ...] [--check] [--png DIR]
Without files it takes every source in the repository. Each `name.flow.yaml` writes `name.svg`
beside it, with the colours of `../palette.yaml`.
--check only reports: layout faults, and an SVG that differs from its source.
--png also saves a picture of each SVG at GitHub's width on a white page, with Chrome, Chromium
or Edge ($CHROME overrides).
Needs PyYAML. Exit status: 0 clean, 1 a layout fault, a stale SVG or a failed picture.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.dont_write_bytecode = True

import yaml  # noqa: E402
from flow_chart import Chart  # noqa: E402
from flow_check import Inspector  # noqa: E402
from flow_svg import SvgWriter  # noqa: E402

PALETTE = Path(__file__).resolve().parents[1] / "palette.yaml"
REPO = Path(__file__).resolve().parents[6]
BROWSERS = (
    "C:/Program Files/Google/Chrome/Application/chrome.exe",
    "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
)


class Screenshot:
    """Pictures of SVG files as GitHub's light theme shows them, to look at.

    Example: ``Screenshot(Path("out")).take(Path("jobs.svg"), 860, 700)`` returns the PNG path.
    """

    def __init__(self, folder):
        names = ("google-chrome", "chromium", "chromium-browser")
        candidates = [os.environ.get("CHROME"), *BROWSERS, *map(shutil.which, names)]
        self.browser = next((c for c in candidates if c and Path(c).is_file()), None)
        self.folder = folder.resolve()
        self.folder.mkdir(parents=True, exist_ok=True)

    def take(self, svg, width, height):
        """The PNG path, or None when no browser produced one."""
        if self.browser is None:
            return None
        svg = svg.resolve()
        shown = min(width, 830)
        high = round(height * shown / width)
        target = self.folder / f"{svg.parent.parent.name}-{svg.stem}.png"
        target.unlink(missing_ok=True)
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as scratch:
            page = Path(scratch) / "page.html"
            page.write_text(f'<body style="margin:16px;background:#ffffff">'
                            f'<img src="{svg.resolve().as_uri()}" width="{shown}">',
                            encoding="utf-8")
            subprocess.run([self.browser, "--headless=new", "--disable-gpu", "--hide-scrollbars",
                            f"--user-data-dir={scratch}/profile", f"--screenshot={target}",
                            f"--window-size={shown + 32},{high + 32}", page.as_uri()],
                           capture_output=True, timeout=120)
        return target if target.is_file() else None


def sources(given):
    """The named sources, or every one in the repository."""
    if given:
        return [Path(g) for g in given]
    return sorted(p for p in REPO.rglob("*.flow.yaml") if "node_modules" not in p.parts)


def draw(source, palette, check, camera):
    """Draw one source and return its problems."""
    chart = Chart(yaml.safe_load(source.read_text(encoding="utf-8")), palette)
    target = source.with_name(source.name.replace(".flow.yaml", ".svg"))
    svg = SvgWriter(palette).write(chart)
    problems = Inspector(chart).faults()
    if check:
        old = target.read_text(encoding="utf-8") if target.is_file() else ""
        if old != svg:
            problems.append(f"{target.name} differs from its source, run draw.py")
    else:
        target.write_text(svg, encoding="utf-8", newline="\n")
    if camera:
        picture = camera.take(target, chart.width, chart.height)
        print(picture or f"{source}: no picture, set $CHROME")
        problems += [] if picture else ["picture failed"]
    return problems


def main():
    """Command line entry of draw.py."""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*")
    ap.add_argument("--check", action="store_true", help="report, write no SVG")
    ap.add_argument("--png", type=Path, help="folder for pictures to look at")
    args = ap.parse_args()
    palette = yaml.safe_load(PALETTE.read_text(encoding="utf-8"))
    camera = Screenshot(args.png) if args.png else None
    found = sources(args.files)
    count = 0
    for source in found:
        for problem in draw(source, palette, args.check, camera):
            print(f"{source}: {problem}")
            count += 1
    print(f"draw: {len(found)} diagrams, {count} problems")
    return 1 if count or not found else 0


if __name__ == "__main__":
    sys.exit(main())
