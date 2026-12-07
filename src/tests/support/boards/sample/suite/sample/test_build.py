import sys
from pathlib import Path

import pytest
from board_tests.suites import BuildSuite

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sample_board import CATALOGUE  # noqa: E402

pytestmark = pytest.mark.ros


class TestBuild(BuildSuite):
    name = "sample"
    catalogue = CATALOGUE
