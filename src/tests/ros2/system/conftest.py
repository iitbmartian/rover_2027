"""Shared by the system suites: the launched stack of a suite's expectations.yaml and its probes."""

from pathlib import Path

import pytest
from rover_test_utils import Probe
from rover_test_utils.system.expectations import Expectations
from rover_test_utils.system.stack import LaunchedStack


@pytest.fixture(scope="module")
def expected(request):
    return Expectations.load(Path(request.path).parent)


@pytest.fixture(scope="module")
def launch_arguments():
    """A suite overrides this to add to the launch arguments of its expectations."""
    return {}


@pytest.fixture(scope="module")
def stack(expected, launch_arguments):
    with LaunchedStack(expected.launch, launch_arguments) as launched:
        yield launched
        print(launched.output()[-6000:])  # shown with a failure


@pytest.fixture
def observer(ros, stack):
    node = Probe("system_observer")
    with ros.running(node):
        yield node
