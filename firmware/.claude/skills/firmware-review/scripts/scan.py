#!/usr/bin/env python3
"""Quick hits in board code: passwords written in the code, and delays.  scan.py <folder>"""

import re
import sys
from pathlib import Path

SKIP = {"Drivers", "Middlewares", "build", "Debug", "Release", ".pio", "managed_components"}
SECRET = re.compile(r'(password|passwd|ssid|token|api_?key)\w*\s*(=|\s)\s*"([^"]+)"', re.IGNORECASE)
PLACEHOLDER = re.compile(r"your|example|changeme|xxx|<", re.IGNORECASE)
DELAY = re.compile(r"\b(HAL_Delay|delay|vTaskDelay)\s*\(")


def sources(root):
    for path in sorted(root.rglob("*")):
        if path.suffix in {".c", ".h", ".cpp", ".hpp", ".ino"} and not SKIP & set(path.parts):
            yield path


def main(folder):
    secrets = delays = files = 0
    for path in sources(Path(folder)):
        files += 1
        for number, line in enumerate(path.read_text(errors="ignore").splitlines(), 1):
            code = line.split("//")[0]
            found = SECRET.search(code)
            if found and not PLACEHOLDER.search(found.group(3)):
                secrets += 1
                print(f"SECRET {path}:{number}: a {found.group(1)} is written in the code")
            if DELAY.search(code):
                delays += 1
                print(f"delay  {path}:{number}: {code.strip()[:80]}")
    print(f"{files} files, {secrets} secrets, {delays} delays (fine at start up, not in the loop)")
    return 1 if secrets else 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sys.exit(main(sys.argv[1]))
