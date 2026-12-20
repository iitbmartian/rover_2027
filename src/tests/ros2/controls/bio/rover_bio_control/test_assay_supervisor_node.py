"""assay_supervisor runs an assay on a goal: a feed frame per sample_period, estimated,
published and stored, and the plot on cancel. The model and the feed are fakes in this test."""

import csv
import math
import threading
import time

import pytest
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_bio_control.assay_supervisor.supervisor_node import AssaySupervisorNode
from rover_bio_control.settings import PackageFiles
from rover_msgs.action import AssayRun
from rover_msgs.msg import AssayReading
from rover_msgs.msg import TubeReading as TubeReadingMsg
from rover_msgs.srv import EstimateConcentration, GetAssayPlot
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, settle, wait_for
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, UInt8

pytestmark = pytest.mark.ros

PERIOD = 0.2  # s, sample_period of these tests
FEED_PERIOD = 0.05  # s
BEST_EFFORT = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
PNG_START = b"\x89PNG\r\n\x1a\n"


class FakeAssayModel(Node):
    """Serves the estimate in its own executor thread, so a slow answer blocks nothing else."""

    def __init__(self, delay=0.0, success=True):
        super().__init__("fake_assay_model")
        self.delay, self.success, self.boxes = delay, success, []
        self.create_service(EstimateConcentration, "biobox/estimate_concentration", self.answer)
        self._spinner = SingleThreadedExecutor()
        self._spinner.add_node(self)
        self._thread = threading.Thread(target=self._spinner.spin, daemon=True)
        self._thread.start()

    def answer(self, request, response):
        self.boxes.append(request.box)
        time.sleep(self.delay)
        response.success, response.message = self.success, "fake"
        response.tubes = [
            TubeReadingMsg(tube="t1_bradford", value=0.5),
            TubeReadingMsg(tube="t2_dpa", value=math.nan),
        ]
        return response

    def close(self):
        self._spinner.shutdown()
        self._thread.join(timeout=5)  # an answer in flight ends before the node goes
        self.destroy_node()


class OperatorProbe(Probe):
    """A Probe that also destroys its run_assay client, which Node.destroy_node leaves behind."""

    def destroy_node(self):
        self.runs.destroy()
        super().destroy_node()


@pytest.fixture
def model():
    made = []

    def make(**kwargs):
        made.append(FakeAssayModel(**kwargs))
        return made[-1]

    yield make
    for fake in made:
        fake.close()


def build(tmp_path, **params):
    values = {"sample_period": PERIOD, "output_folder": str(tmp_path), **params}
    overrides = [Parameter(k, value=v) for k, v in values.items()]
    name = "assay_supervisor"
    return AssaySupervisorNode(
        cli_args=PackageFiles().cli_args(name), parameter_overrides=overrides
    )


def operator(box=2, feed=True):
    """The neighbours: box_supervisor's active_box, the driver's feed, and the operator."""
    probe = OperatorProbe("assay_operator")
    probe.box_pub = probe.create_publisher(UInt8, "biobox/active_box", LATCHED)
    probe.box_pub.publish(UInt8(data=box))
    if feed:
        probe.every(FEED_PERIOD, lambda: frame(probe), CompressedImage, "feed", BEST_EFFORT)
    probe.listen("biobox/assay_running", Bool, LATCHED)
    probe.listen("biobox/readings", AssayReading)
    probe.runs = ActionClient(probe, AssayRun, "biobox/run_assay")
    return probe


def frame(probe):
    msg = CompressedImage(format="jpeg", data=b"\xff\xd8jpeg\xff\xd9")
    msg.header.stamp = probe.get_clock().now().to_msg()
    return msg


def send_goal(probe):
    wait_for(probe.runs.server_is_ready, 10, "the run_assay server")
    settle(0.3)  # let the latched active_box reach the supervisor
    future = probe.runs.send_goal_async(AssayRun.Goal())
    wait_for(future.done, 10, "the goal answer")
    return future.result()


def cancel(handle):
    wait_for(handle.cancel_goal_async().done, 10, "the cancel answer")
    result = handle.get_result_async()
    wait_for(result.done, 10, "the result")
    return result.result()


def running_states(probe):
    return [m.data for m in probe.messages("biobox/assay_running")]


def test_a_run_samples_publishes_stores_and_returns_the_plot_on_cancel(ros, tmp_path, model):
    fake = model()
    probe = operator(box=2)
    with ros.running(probe, build(tmp_path)):
        wait_for(lambda: running_states(probe) == [False], 10, "assay_running False at start")
        handle = send_goal(probe)
        assert handle.accepted
        wait_for(lambda: running_states(probe)[-1:] == [True], 10, "assay_running True")
        started = time.monotonic()
        wait_for(lambda: probe.count("biobox/readings") >= 4, 10, "4 readings")
        elapsed = time.monotonic() - started
        answer = cancel(handle)
        wait_for(lambda: running_states(probe)[-1:] == [False], 10, "assay_running False")
        plot = probe.call(GetAssayPlot, "biobox/assay_plot", GetAssayPlot.Request())
    assert elapsed > 2 * PERIOD  # about one per period, not one per feed frame
    assert answer.status == GoalStatus.STATUS_CANCELED
    result = answer.result
    assert result.plot.format == "png" and bytes(result.plot.data).startswith(PNG_START)
    assert result.sample_count >= 4
    reading = probe.messages("biobox/readings")[0]
    assert [t.tube for t in reading.tubes] == ["t1_bradford", "t2_dpa"]
    assert reading.header.stamp.sec > 0
    assert set(fake.boxes) == {2}
    folder = tmp_path / result.saved_folder.rsplit("/", 1)[-1]
    assert str(folder) == result.saved_folder and folder.name.endswith("_box2")
    with open(folder / "readings.csv", encoding="utf-8") as file:
        rows = list(csv.reader(file))
    assert rows[0] == ["stamp_iso", "stamp_s", "box", "tube", "value"]
    assert len(rows) - 1 == 2 * result.sample_count
    assert {r[4] for r in rows[1:]} == {"0.5", "nan"}
    assert len(list((folder / "frames").iterdir())) == result.sample_count
    assert (folder / "plot.png").read_bytes() == bytes(result.plot.data)
    assert plot.success and bytes(plot.plot.data).startswith(PNG_START)


def test_without_a_feed_every_sample_is_stale(ros, tmp_path, model):
    model()
    probe = operator(feed=False)
    with ros.running(probe, build(tmp_path)):
        handle = send_goal(probe)
        assert handle.accepted
        settle(5 * PERIOD)
        result = cancel(handle).result
    assert result.sample_count == 0
    assert result.stale_count >= 3
    assert probe.count("biobox/readings") == 0


def test_a_late_estimate_is_dropped(ros, tmp_path, model):
    model(delay=0.6)
    probe = operator()
    with ros.running(probe, build(tmp_path, estimate_timeout=0.3)):
        handle = send_goal(probe)
        settle(8 * PERIOD)
        result = cancel(handle).result
    assert result.sample_count >= 1
    assert probe.count("biobox/readings") == 0
    with open(f"{result.saved_folder}/readings.csv", encoding="utf-8") as file:
        assert len(list(csv.reader(file))) == 1  # header only


def test_a_failed_estimate_keeps_the_frame_without_a_row(ros, tmp_path, model):
    model(success=False)
    probe = operator()
    with ros.running(probe, build(tmp_path)):
        handle = send_goal(probe)
        settle(4 * PERIOD)
        result = cancel(handle).result
    assert result.sample_count >= 1
    assert probe.count("biobox/readings") == 0
    frames = list((tmp_path / result.saved_folder.rsplit("/", 1)[-1] / "frames").iterdir())
    assert len(frames) == result.sample_count


def test_a_second_goal_is_rejected_while_one_runs(ros, tmp_path, model):
    model()
    probe = operator()
    with ros.running(probe, build(tmp_path)):
        first = send_goal(probe)
        assert first.accepted
        assert not send_goal(probe).accepted
        cancel(first)


def test_no_goal_without_the_assay_model(ros, tmp_path):
    probe = operator()
    with ros.running(probe, build(tmp_path)):
        assert not send_goal(probe).accepted
        assert running_states(probe)[-1:] == [False]


def test_no_goal_while_no_box_is_active(ros, tmp_path, model):
    model()
    probe = operator(box=0)
    with ros.running(probe, build(tmp_path)):
        assert not send_goal(probe).accepted


def test_the_plot_service_says_no_run_yet_before_any_run(ros, tmp_path):
    probe = operator()
    with ros.running(probe, build(tmp_path)):
        answer = probe.call(GetAssayPlot, "biobox/assay_plot", GetAssayPlot.Request())
    assert (answer.success, answer.message) == (False, "no run yet")


def test_the_run_assay_server_leaves_the_graph_with_the_node(ros, tmp_path):
    probe = operator()
    with ros.running(probe):
        with ros.running(build(tmp_path)):
            wait_for(probe.runs.server_is_ready, 10, "the run_assay server")
        wait_for(lambda: not probe.runs.server_is_ready(), 10, "the server gone")


def test_a_run_folder_that_cannot_be_made_aborts_the_goal_and_frees_the_next(
    ros, tmp_path, model, monkeypatch
):
    from rover_bio_control.assay_supervisor import supervisor_node

    opened = supervisor_node.RunStore.open
    calls = []

    def open_once_failing(*args):
        calls.append(args)
        if len(calls) == 1:
            raise PermissionError("output_folder is not writable")
        return opened(*args)

    monkeypatch.setattr(supervisor_node.RunStore, "open", open_once_failing)
    model()
    probe = operator()
    with ros.running(probe, build(tmp_path)):
        first = send_goal(probe)
        result = first.get_result_async()
        wait_for(result.done, 10, "the first result")
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert running_states(probe)[-1:] == [False]
        second = send_goal(probe)
        assert second.accepted
        wait_for(lambda: probe.count("biobox/readings") >= 1, 10, "a reading of the second run")
        cancel(second)


def test_a_stopped_supervisor_leaves_assay_running_false(ros, tmp_path, model):
    model()
    probe = operator()
    with ros.running(probe):
        with ros.running(build(tmp_path)):
            assert send_goal(probe).accepted
            wait_for(lambda: running_states(probe)[-1:] == [True], 10, "assay_running True")
        wait_for(lambda: running_states(probe)[-1:] == [False], 10, "assay_running False")


def test_ticks_per_period_must_be_positive(tmp_path):
    with pytest.raises(ValueError, match="ticks_per_period"):
        build(tmp_path, ticks_per_period=0)


def test_frames_of_a_newly_selected_box_are_not_stored_in_the_run(ros, tmp_path, model):
    fake = model()
    probe = operator(box=2)
    with ros.running(probe, build(tmp_path)):
        handle = send_goal(probe)
        wait_for(lambda: probe.count("biobox/readings") >= 2, 10, "2 readings")
        probe.box_pub.publish(UInt8(data=3))
        settle(2 * PERIOD)  # an estimate already on its way may still land
        before = probe.count("biobox/readings")
        settle(5 * PERIOD)
        after = probe.count("biobox/readings")
        result = cancel(handle).result
    assert after == before
    assert result.stale_count >= 3
    assert set(fake.boxes) == {2}
