"""panorama_supervisor: turn, wait, photo, frame_count times, then a StitchPanorama goal."""

import threading
import time

import pytest
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.client import GoalStatus
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.task import Future
from rover_bio_control.panorama_supervisor.supervisor_node import (
    PanoramaSupervisorNode,
    _PanoramaRun,
)
from rover_bio_control.settings import PackageFiles
from rover_msgs.action import StitchPanorama, TakePanorama
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float64

pytestmark = pytest.mark.ros

CAMERA_QOS = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
FAST = {"frame_count": 3, "frame_period": 0.2, "camera_timeout": 0.5}


def build(**params):
    overrides = [Parameter(k, value=v) for k, v in {**FAST, **params}.items()]
    return PanoramaSupervisorNode(
        cli_args=PackageFiles().cli_args("panorama_supervisor"), parameter_overrides=overrides
    )


class FakeStitcher(Node):
    """Serves biobox/stitch_panorama: records the goal, answers at once or holds until canceled."""

    def __init__(self, hold=False):
        super().__init__("fake_stitcher")
        self.goals = []
        self.canceled = False
        self._hold = hold
        self._release = Future()
        self._server = ActionServer(
            self,
            StitchPanorama,
            "biobox/stitch_panorama",
            execute_callback=self.on_goal,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self.on_cancel,
        )

    def destroy_node(self):
        self._server.destroy()  # rclpy leaves action servers out of destroy_node
        super().destroy_node()

    def on_cancel(self, _):
        self.canceled = True
        self._release.set_result(None)
        return CancelResponse.ACCEPT

    async def on_goal(self, goal_handle):
        self.goals.append(goal_handle.request)
        if self._hold:
            await self._release
            goal_handle.canceled()
            return StitchPanorama.Result(success=False, message="canceled", method="failed")
        goal_handle.succeed()
        return StitchPanorama.Result(
            success=True,
            message="stitched",
            method="features",
            saved_path="/x/panorama.jpg",
            panorama=CompressedImage(format="jpeg", data=b"pano"),
        )


class Operator(Probe):
    """Sends TakePanorama goals, plays the camera, and records pan_target and feedback."""

    def __init__(self, camera=True):
        super().__init__("operator")
        self.listen("biobox/pan_target", Float64)
        self.feedback = []
        self.client = ActionClient(self, TakePanorama, "biobox/take_panorama")
        if camera:
            self._count = 0
            self.every(0.05, self._frame, CompressedImage, "panorama_camera", CAMERA_QOS)

    def destroy_node(self):
        self.client.destroy()
        super().destroy_node()

    def _frame(self):
        self._count += 1
        return CompressedImage(format="jpeg", data=f"frame{self._count}".encode())

    def send(self):
        wait_for(self.client.server_is_ready, 10, "the take_panorama server")
        sent = self.client.send_goal_async(TakePanorama.Goal(), self.feedback.append)
        wait_for(sent.done, 10, "the goal answer")
        return sent.result()

    @staticmethod
    def result_of(handle, timeout=20):
        future = handle.get_result_async()
        wait_for(future.done, timeout, "the panorama result")
        return future.result()


def test_a_goal_turns_takes_photos_and_returns_the_stitch(ros):
    stitcher, operator = FakeStitcher(), Operator()
    node = build(angles_deg=[0.0, 90.0, 180.0])
    with ros.running(stitcher, operator, node):
        handle = operator.send()
        assert handle.accepted
        answer = Operator.result_of(handle)
    result = answer.result
    assert answer.status == GoalStatus.STATUS_SUCCEEDED
    assert (result.success, result.method, result.saved_path) == (
        True,
        "features",
        "/x/panorama.jpg",
    )
    assert bytes(result.panorama.data) == b"pano"
    targets = [m.data for m in operator.messages("biobox/pan_target")]
    assert targets == pytest.approx([0.0, 1.5707963, 3.1415927])
    goal = stitcher.goals[0]
    assert len(goal.frames) == 3 and list(goal.angles_deg) == [0.0, 90.0, 180.0]
    stages = [f.feedback.stage for f in operator.feedback]
    assert "capturing" in stages and stages[-1] == "stitching"
    assert max(f.feedback.frames_taken for f in operator.feedback) == 3
    assert {f.feedback.frame_count for f in operator.feedback} == {3}


def test_without_angles_nothing_turns(ros):
    stitcher, operator = FakeStitcher(), Operator()
    with ros.running(stitcher, operator, build()):
        Operator.result_of(operator.send())
    assert operator.count("biobox/pan_target") == 0
    assert list(stitcher.goals[0].angles_deg) == []


def test_a_cancel_during_capture_stitches_nothing(ros):
    stitcher, operator = FakeStitcher(), Operator()
    with ros.running(stitcher, operator, build(frame_period=1.0)):
        handle = operator.send()
        wait_for(lambda: operator.feedback, 5, "capture feedback")
        handle.cancel_goal_async()
        answer = Operator.result_of(handle)
    assert answer.status == GoalStatus.STATUS_CANCELED
    assert stitcher.goals == []


def test_a_cancel_during_the_stitch_cancels_the_stitch(ros):
    stitcher, operator = FakeStitcher(hold=True), Operator()
    with ros.running(stitcher, operator, build()):
        handle = operator.send()
        wait_for(lambda: stitcher.goals, 10, "the stitch goal")
        handle.cancel_goal_async()
        answer = Operator.result_of(handle)
    assert answer.status == GoalStatus.STATUS_CANCELED
    assert stitcher.canceled


def test_a_second_goal_is_refused_while_one_runs(ros):
    stitcher, operator = FakeStitcher(), Operator()
    with ros.running(stitcher, operator, build(frame_period=1.0)):
        first = operator.send()
        second = operator.send()
        assert first.accepted and not second.accepted
        first.cancel_goal_async()
        Operator.result_of(first)


def test_a_silent_camera_aborts(ros):
    stitcher, operator = FakeStitcher(), Operator(camera=False)
    with ros.running(stitcher, operator, build()):
        answer = Operator.result_of(operator.send())
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert (answer.result.success, answer.result.message) == (False, "no camera frame")
    assert stitcher.goals == []


def test_a_missing_stitcher_aborts(ros):
    operator = Operator()
    node = build()
    with ros.running(operator, node):
        # the fake stitcher of an earlier test can linger in the graph for a moment
        wait_for(lambda: not node._stitch.server_is_ready(), 10, "no stitch server")
        answer = Operator.result_of(operator.send())
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert answer.result.message == "stitcher not available"


def test_a_stitcher_that_never_answers_is_canceled_and_the_goal_aborts(ros):
    stitcher, operator = FakeStitcher(hold=True), Operator()
    with ros.running(stitcher, operator, build(stitch_timeout=0.5)):
        answer = Operator.result_of(operator.send())
        wait_for(lambda: stitcher.canceled, 5, "the stitch goal canceled")
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert answer.result.message == "stitcher did not answer in 0.5 s"


class SlowGoalHandle:
    """Counts the ends of a goal; each end takes a while, so two racing ends overlap."""

    def __init__(self):
        self.ends = []

    def _end(self, status):
        time.sleep(0.1)
        self.ends.append(status)

    def abort(self):
        self._end("abort")

    def succeed(self):
        self._end("succeed")


def test_a_stitch_result_and_the_stitch_timeout_at_once_end_the_goal_once():
    handle = SlowGoalHandle()
    run = _PanoramaRun(handle, steps=None)
    barrier = threading.Barrier(2)

    def end(status):
        barrier.wait()
        run.end(status, TakePanorama.Result(message=status))

    threads = [threading.Thread(target=end, args=(s,)) for s in ("abort", "succeed")]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert len(handle.ends) == 1
    assert run.finished.result().message == handle.ends[0]
