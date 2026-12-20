import pytest
from board_tests.suites import SettingsSuite

pytestmark = pytest.mark.ros


class TestSettings(SettingsSuite):
    name = "biobox"
