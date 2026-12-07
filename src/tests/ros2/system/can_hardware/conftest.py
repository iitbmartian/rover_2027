"""The CAN suite needs vcan0, with fake boards on it that answer as the firmware does."""

import pytest
from can_boards import require_bus
from firmware_boards import FirmwareBoards
from rover_test_utils.system.stack import LaunchedStack


@pytest.fixture(scope="module")
def boards():
    require_bus()
    fake = FirmwareBoards()
    yield fake
    fake.close()


@pytest.fixture(scope="module")
def stack(boards, expected, launch_arguments):
    """The shared stack, started only with the bus there and the boards listening."""
    with LaunchedStack(expected.launch, launch_arguments) as launched:
        yield launched
        print(launched.output()[-6000:])
