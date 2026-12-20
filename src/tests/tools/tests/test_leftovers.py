"""Nodes whose launch is gone: which programs count, and that they really end."""

import subprocess
import sys
import time

import pytest

from stack.leftovers import Leftovers

pytestmark = pytest.mark.unit

NODE = "import time\ntime.sleep(60)\n"


@pytest.fixture
def node(tmp_path):
    """A program that looks like a node of the checkout tmp_path."""
    path = tmp_path / "install" / "pkg" / "lib" / "brake_node"
    path.parent.mkdir(parents=True)
    path.write_text(NODE)
    return [sys.executable, str(path), "--ros-args", "-r", "__node:=brake"]


def wait_until(true):
    end = time.monotonic() + 10
    while not true() and time.monotonic() < end:
        time.sleep(0.05)
    assert true()


def test_a_node_whose_launch_died_is_found_and_ended(tmp_path, node):
    start = f"import subprocess; subprocess.Popen({node!r}, start_new_session=True)"
    subprocess.run([sys.executable, "-c", start], check=True)  # the launch ends, the node stays
    leftovers = Leftovers(tmp_path)
    wait_until(lambda: [left.node for left in leftovers.find()] == ["brake"])
    assert leftovers.end(wait=5) == ["brake"]
    assert leftovers.find() == []


def test_a_node_that_its_launch_holds_is_left_alone(tmp_path, node):
    held = subprocess.Popen(node)
    try:
        time.sleep(0.3)
        assert Leftovers(tmp_path).end(wait=1) == [] and held.poll() is None
    finally:
        held.kill()
        held.wait()


def test_a_node_of_another_checkout_is_left_alone(tmp_path, node):
    start = f"import subprocess; print(subprocess.Popen({node!r}, start_new_session=True).pid)"
    words = [sys.executable, "-c", start]
    subprocess.run(words, check=True, stdout=subprocess.DEVNULL)
    try:
        wait_until(lambda: Leftovers(tmp_path).find())
        assert Leftovers(tmp_path / "other").find() == []
    finally:
        Leftovers(tmp_path).end(wait=5)
