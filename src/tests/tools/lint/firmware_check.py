#!/usr/bin/env python3
"""Fail if a firmware board lacks its manifest or one of its four tests. test_check.py runs it.

Also: the portable sources and the configuration header include no chip header, a suite belongs to
a board, and a board name is used once.
"""

import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "support" / "boards"))
from board_tests.manifest import LINKS, MANIFEST, Catalogue

SUITE_FILES = (*(f"test_{n}.py" for n in ("settings", "frames", "talk", "build")), "host.cpp")
CHIP_HEADER = re.compile(
    r'^\s*#\s*include\s*[<"]((?:stm32|esp_|esp32|Arduino|WiFi|Wire|SPI|HardwareSerial|freertos/|'
    r'driver/|main\.h|cmsis|core_cm)[^">]*)[">]',
    re.MULTILINE,
)


def _chip_headers(board):
    found = []
    for name in (*board.sources, board.header):
        path = board.folder / name
        if not name or not path.is_file():
            found.append(f"{name or 'header'} is missing")
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        found += [f"{name} includes the chip header {h}" for h in CHIP_HEADER.findall(text)]
    return found


def board_problems(board):
    if not (board.folder / MANIFEST).is_file():
        listed = f"firmware/{board.chip}/imported.txt"
        return [f"has no {MANIFEST}: add it, or list the folder in {listed} for a compile check"]
    found = []
    if board.data.get("board") != board.name:
        found.append(f"{MANIFEST}: board must be the folder name")
    if board.link not in LINKS:
        found.append(f"{MANIFEST}: link must be one of {', '.join(LINKS)}")
    found += [f"{MANIFEST}: {k} is empty" for k in ("sources", "build") if not board.data.get(k)]
    found += _chip_headers(board)
    found += [f"its suite: {f} is missing" for f in SUITE_FILES if not (board.suite / f).is_file()]
    return found


def problems(root):
    catalogue = Catalogue.of_repository(root)
    folders = catalogue.folders()
    found = []
    for folder in folders:
        where = folder.relative_to(root).as_posix()
        found += [f"{where} {p}" for p in board_problems(catalogue.load(folder))]
    names = [f.name for f in folders]
    found += [f"two boards are named {n}" for n in sorted(set(names)) if names.count(n) > 1]
    for suite in sorted(catalogue.suites.glob("*")):
        if suite.is_dir() and suite.name not in names and any(suite.glob("test_*.py")):
            found.append(f"src/tests/ros2/firmware/{suite.name} has no board under firmware/")
    return found
