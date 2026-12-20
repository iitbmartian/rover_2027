"""The ROS side of the Bench pages (tools/pi/bench/bench_link.py) with the real bench node: a run
goes on past one goal, a stop ends it, a silent page lets the board stop by itself."""

import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from bench_process import BenchProcess
from rover_test_utils import settle, wait_for
from test_bench_node import BOARD, BenchSide

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "tools" / "pi"))
from bench.bench_link import BenchNames, BenchNode  # noqa: E402
from bench.board_forms import BoardForms  # noqa: E402

pytestmark = pytest.mark.ros
FORMS = {BOARD: BoardForms.load(REPO / "configs")[BOARD]}
NAMES = BenchNames("bench/run", "bench/stop_all", goal=0.6, renew=0.2)


class Page:
    """Sends like BenchSession: what runs now, 50 times a second."""

    def __init__(self, seconds, **values):
        self.node = BenchNode(FORMS, {BOARD: "stm32"}, NAMES)
        values = {"M1": 0.0, "M2": 0.0, **values}
        self.run = SimpleNamespace(values=values, ends_at=time.monotonic() + seconds)

    def send(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = time.monotonic()
            self.node.send({BOARD: self.run} if now < self.run.ends_at else {}, now)
            time.sleep(0.02)


def ready(side):
    side.wait_for_bench()


@pytest.mark.limit(60)
def test_a_run_longer_than_a_goal_goes_on_without_a_gap_and_ends_in_time(ros, tmp_path):
    side, page = BenchSide(), Page(60.0, M2=0.3)
    with ros.running(side, page.node), BenchProcess.running(tmp_path):
        ready(side)
        wait_for(lambda: page.node._client.server_is_ready(), 10.0, "the bench node")
        page.run.ends_at = time.monotonic() + 1.6
        page.send(1.5)
        duties = [m.motor2.duty for m in side.messages(f"hw/{BOARD}/bench_command")]
        assert len(duties) > 50 and set(duties) == {0.3}  # no zero between two goals
        assert page.node.ended(BOARD, page.run) == ""
        page.send(0.3)
        wait_for(
            lambda: side.messages(f"hw/{BOARD}/bench_command")[-1].motor2.duty == 0.0, 2.0, "0"
        )


@pytest.mark.limit(60)
def test_a_stop_and_a_silent_page_both_end_the_run(ros, tmp_path):
    side, page = BenchSide(), Page(60.0, M1=0.2)
    with ros.running(side, page.node), BenchProcess.running(tmp_path):
        ready(side)
        wait_for(lambda: page.node._client.server_is_ready(), 10.0, "the bench node")
        page.send(0.5)
        assert side.duties()[-1] == 0.2
        page.node.send({}, time.monotonic())  # a person pressed Stop
        wait_for(lambda: side.duties()[-1] == 0.0, 0.5, "the zeros of the stop")
        page.send(0.5)
        wait_for(lambda: side.duties()[-1] == 0.2, 1.0, "the next run")
        settle(0.8)  # nobody renews: the goal ends by itself
        assert side.duties()[-1] == 0.0


@pytest.mark.limit(60)
def test_stop_all_of_anyone_ends_the_run_with_its_reason(ros, tmp_path):
    side, page = BenchSide(), Page(60.0, M1=0.2)
    with ros.running(side, page.node), BenchProcess.running(tmp_path):
        ready(side)
        wait_for(lambda: page.node._client.server_is_ready(), 10.0, "the bench node")
        page.send(0.5)
        wait_for(page.node._stop_client.service_is_ready, 5.0, "stop_all")
        page.node.stop_all()
        wait_for(lambda: page.node.ended(BOARD, page.run) != "", 1.0, "the reason")
        assert side.duties()[-1] == 0.0
