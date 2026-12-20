"""panorama_supervisor: serves TakePanorama. For each of frame_count steps it publishes the pan
angle, waits frame_period and keeps the newest camera frame, then sends the frames to
panorama_stitcher as a StitchPanorama goal and returns its result.

A timer moves the capture on and the goal awaits the end, so nothing blocks the executor.
"""

import threading
import time

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.client import GoalStatus
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.task import Future
from rover_msgs.action import StitchPanorama, TakePanorama
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float64

from rover_bio_control.panorama_supervisor.capture_plan import CapturePlan
from rover_bio_control.panorama_supervisor.capture_steps import CaptureSteps
from rover_bio_control.settings import PackageFiles

NO_STITCHER = "stitcher not available"


class PanoramaSupervisorNode(Node):
    """One panorama at a time; a second goal is refused while one runs.

    Example:
        ros2 run rover_bio_control panorama_supervisor --ros-args \\
            --params-file configs/bio/nodes/panorama_supervisor.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("panorama_supervisor", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        self._plan = CapturePlan.from_settings(
            frame_count=int(read("frame_count")),
            frame_period=float(read("frame_period")),
            angles_deg=self._angles(),
        )
        self._camera_timeout = float(read("camera_timeout"))
        self._stitch_timeout = float(read("stitch_timeout"))  # s
        tick_period = float(read("tick_period"))  # s
        camera_depth = int(read("qos.camera_depth"))
        pan_target_depth = int(read("qos.pan_target_depth"))
        names = [
            "frame_count",
            "frame_period",
            "camera_timeout",
            "stitch_timeout",
            "tick_period",
            "qos.camera_depth",
            "qos.pan_target_depth",
        ]
        NodeParameters.guard(self, names, positive=names, fixed=(*names, "angles_deg"))
        group = ReentrantCallbackGroup()
        self._run = None  # the goal running now, or None
        self._busy = False  # set when a goal is accepted, before its run starts
        self._busy_lock = threading.Lock()  # goals can arrive on parallel threads
        self._pan = self.create_publisher(Float64, "pan_target", pan_target_depth)
        camera_qos = QoSProfile(depth=camera_depth, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            CompressedImage, "camera_image", self.on_frame, camera_qos, callback_group=group
        )
        self._stitch = ActionClient(self, StitchPanorama, "stitch", callback_group=group)
        self._server = ActionServer(
            self,
            TakePanorama,
            "take_panorama",
            execute_callback=self.on_goal,
            goal_callback=self.on_goal_request,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.create_timer(tick_period, self.on_tick, callback_group=group)

    def destroy_node(self):
        """Also remove the action server and client, which Node.destroy_node leaves behind."""
        self._server.destroy()
        self._stitch.destroy()
        super().destroy_node()

    def _angles(self):
        """angles_deg in deg. rcl drops an empty list from a parameter file, so unset is empty."""
        if not self.has_parameter("angles_deg"):
            self.declare_parameter("angles_deg", None, ParameterDescriptor(dynamic_typing=True))
        return list(self.get_parameter("angles_deg").value or [])

    def on_goal_request(self, _goal):
        """Refuse a goal while one runs."""
        with self._busy_lock:
            if self._busy:
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def on_frame(self, msg):
        """Hand each camera frame to the capture that runs."""
        run = self._run
        if run is not None:
            run.steps.on_frame(msg, time.monotonic())

    async def on_goal(self, goal_handle):
        """Capture, stitch, and return the stitch result."""
        try:
            if not self._stitch.server_is_ready():
                goal_handle.abort()
                return self._failed(NO_STITCHER)
            run = _PanoramaRun(goal_handle, CaptureSteps(self._plan, self._camera_timeout))
            run.steps.start(time.monotonic())
            self._run = run
            return await run.finished
        finally:
            self._run = None
            with self._busy_lock:
                self._busy = False

    def on_tick(self):
        """Move the capture on, or watch for a cancel during the stitch."""
        run = self._run
        if run is None or run.finished.done():
            return
        if run.stitch_handle is not None or run.stitching:
            self._watch_stitch(run)
            return
        self._capture(run)

    def _capture(self, run):
        if run.goal_handle.is_cancel_requested:
            run.steps.cancel()
            run.end("canceled", self._failed("canceled"))
            return
        angle = run.steps.tick(time.monotonic())
        if angle is not None:
            self._pan.publish(Float64(data=float(angle)))
        if run.steps.frames_taken != run.reported:
            run.reported = run.steps.frames_taken
            self._feedback(run, "capturing")
        if run.steps.failed_message:
            run.end("abort", self._failed(run.steps.failed_message))
        elif run.steps.is_done:
            self._send_stitch(run)

    def _send_stitch(self, run):
        if not self._stitch.server_is_ready():
            run.end("abort", self._failed(NO_STITCHER))
            return
        run.stitching = True
        self._feedback(run, "stitching")
        goal = StitchPanorama.Goal(frames=list(run.steps.frames), angles_deg=self._plan.angles_deg)
        self._stitch.send_goal_async(goal).add_done_callback(lambda f: self._on_stitch_sent(run, f))

    def _on_stitch_sent(self, run, future):
        handle = future.result()
        if not handle.accepted:
            run.end("abort", self._failed("stitch goal refused"))
            return
        run.stitch_handle = handle
        run.stitch_deadline = time.monotonic() + self._stitch_timeout
        handle.get_result_async().add_done_callback(lambda f: self._on_stitched(run, f))

    def _watch_stitch(self, run):
        if run.stitch_handle is None or run.cancel_sent:
            return
        if time.monotonic() >= run.stitch_deadline:
            run.cancel_sent = True
            run.stitch_handle.cancel_goal_async()
            message = f"stitcher did not answer in {self._stitch_timeout:g} s"
            run.end("abort", self._failed(message))
        elif run.goal_handle.is_cancel_requested:
            run.cancel_sent = True
            run.stitch_handle.cancel_goal_async()

    def _on_stitched(self, run, future):
        answer = future.result()
        stitched = answer.result
        result = TakePanorama.Result(
            success=stitched.success,
            message=stitched.message,
            method=stitched.method,
            saved_path=stitched.saved_path,
            panorama=stitched.panorama,
        )
        if answer.status == GoalStatus.STATUS_CANCELED or run.goal_handle.is_cancel_requested:
            run.end("canceled", result)
        else:
            run.end("succeed" if stitched.success else "abort", result)

    def _feedback(self, run, stage):
        run.goal_handle.publish_feedback(
            TakePanorama.Feedback(
                frames_taken=run.steps.frames_taken,
                frame_count=self._plan.frame_count,
                stage=stage,
            )
        )

    @staticmethod
    def _failed(message):
        return TakePanorama.Result(success=False, message=message, method="failed")


class _PanoramaRun:
    """The state of one TakePanorama goal: its capture, its stitch goal and its end."""

    def __init__(self, goal_handle, steps):
        self.goal_handle = goal_handle
        self.steps = steps
        self.finished = Future()
        self._end_lock = threading.Lock()
        self.reported = -1  # frames_taken last sent as feedback
        self.stitching = False
        self.stitch_handle = None
        self.stitch_deadline = None  # s, monotonic, set when the stitch goal is accepted
        self.cancel_sent = False

    def end(self, status, result):
        """Close the goal with status "succeed", "abort" or "canceled" and hand back result."""
        with self._end_lock:  # the timer and the stitch result can end it at once; one wins
            if self.finished.done():
                return
            getattr(self.goal_handle, status)()
            self.finished.set_result(result)


def main():
    NodeProcess.run(PanoramaSupervisorNode, make_executor=MultiThreadedExecutor)


if __name__ == "__main__":
    main()
