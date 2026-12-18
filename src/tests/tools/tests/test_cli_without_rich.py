"""The rover command starts on a computer without rich: CI's lint job, and before `rover setup`."""

import subprocess
import sys
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

ROOT = Path(__file__).resolve().parents[4]
RUN = """
import runpy, sys
sys.modules["rich"] = None  # every import of rich now fails
sys.argv = ["rover", *sys.argv[1:]]
runpy.run_path("tools/rover", run_name="__main__")
"""


@pytest.mark.parametrize(
    ("words", "code", "said"),
    [
        (["help"], 0, "build"),
        (["--dry-run", "setup", "--ci"], 0, ""),
        (["bild"], 2, "invalid choice"),
    ],
)
def test_the_command_works_without_rich(words, code, said):
    done = subprocess.run(
        [sys.executable, "-c", RUN, *words], cwd=ROOT, capture_output=True, text=True, timeout=60
    )
    assert done.returncode == code, done.stderr
    assert said in done.stdout + done.stderr
    assert "Traceback" not in done.stderr
