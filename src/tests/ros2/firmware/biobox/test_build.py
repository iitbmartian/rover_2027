import pytest
from board_tests.suites import BuildSuite

pytestmark = pytest.mark.ros


class TestBuild(BuildSuite):
    name = "biobox"
