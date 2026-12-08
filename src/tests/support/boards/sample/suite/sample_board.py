"""Where the sample board and its suite are."""

from pathlib import Path

from board_tests.manifest import Catalogue

SAMPLE = Path(__file__).resolve().parents[1]
CATALOGUE = Catalogue(SAMPLE / "firmware", SAMPLE / "suite")
