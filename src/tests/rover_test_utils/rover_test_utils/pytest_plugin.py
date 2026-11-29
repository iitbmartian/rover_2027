"""pytest plugin shared by every package. Enable it from a conftest.py:

    pytest_plugins = ["rover_test_utils.pytest_plugin"]

It registers the layer markers, gives every test a time limit, and provides the `ros` fixture.
"""

import os
import signal

import pytest

from rover_test_utils.session import RosSession, isolate_domain

LAYERS = {
    "unit": "needs no running ROS: plain logic, files, data",
    "ros": "a node or several, run with fake neighbours",
    "rostest": "a launch file started as real processes, run with launch_testing",
    "sim": "needs the simulator, runs only with ROVER_SIM=1",
}
DEFAULT_LIMIT = int(os.environ.get("ROVER_TEST_TIMEOUT", "120"))


def pytest_configure(config):
    isolate_domain()
    for name, doc in LAYERS.items():
        config.addinivalue_line("markers", f"{name}: {doc}")
    config.addinivalue_line("markers", "limit(seconds): fail the test if it runs longer")


def pytest_collection_modifyitems(config, items):
    """Keep the slow simulator tests out of colcon test unless asked for."""
    if os.environ.get("ROVER_SIM") == "1":
        return
    skip = pytest.mark.skip(reason="simulator test, run with ROVER_SIM=1")
    for item in items:
        if item.get_closest_marker("sim"):
            item.add_marker(skip)


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_call(item):
    marker = item.get_closest_marker("limit")
    seconds = int(marker.args[0]) if marker else DEFAULT_LIMIT

    def too_slow(signum, frame):
        raise TimeoutError(f"test ran longer than {seconds} s")

    previous = signal.signal(signal.SIGALRM, too_slow)
    signal.alarm(seconds)
    try:
        yield
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, previous)


@pytest.fixture(scope="session")
def ros_args():
    """Arguments for rclpy.init. A package conftest overrides this to set parameters."""
    return []


@pytest.fixture(scope="session")
def ros(ros_args):
    session = RosSession(ros_args)
    yield session
    session.close()
