"""assay_supervisor: runs one assay on the active biobox while the operator lets it.

On an AssayRun goal it takes the newest feed frame every sample_period, asks assay_model for the
concentration of each tube, publishes the readings and stores them with the frame in a new run
folder. A cancel ends the run: the plot is drawn, saved and returned. Values come from
configs/bio/nodes/assay_supervisor.yaml, names from configs/bio/names.yaml.
"""

import math
import threading
import time

from builtin_interfaces.msg import Time
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rover_msgs.action import AssayRun
from rover_msgs.msg import AssayReading
from rover_msgs.msg import TubeReading as TubeReadingMsg
from rover_msgs.srv import EstimateConcentration, GetAssayPlot
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, UInt8

from rover_bio_control.assay_supervisor.plot_renderer import PlotRenderer
from rover_bio_control.assay_supervisor.reading_history import ReadingHistory
from rover_bio_control.assay_supervisor.run_store import RunStore
from rover_bio_control.assay_supervisor.sampler import Sampler
from rover_bio_control.settings import PackageFiles

NUMBERS = ["sample_period", "estimate_timeout", "plot.width_px", "plot.height_px", "plot.dpi"]
NUMBERS += ["ticks_per_period", "qos.feed_depth", "qos.readings_depth"]


def stamp_seconds(stamp):
    """A builtin_interfaces/Time as seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def stamp_message(seconds):
    """Seconds as a builtin_interfaces/Time."""
    whole = math.floor(seconds)
    return Time(sec=int(whole), nanosec=min(int(round((seconds - whole) * 1e9)), 999_999_999))


def png_message(png, stamp):
    """PNG bytes as a sensor_msgs/CompressedImage."""
    msg = CompressedImage(format="png", data=png)
    msg.header.stamp = stamp
    return msg


class Estimate:
    """One estimate on its way: the call, when it was sent (monotonic s) and the frame it is for."""

    def __init__(self, future, sent_at, frame):
        self.future, self.sent_at, self.frame = future, sent_at, frame


class AssaySupervisorNode(Node):
    """Serves run_assay and assay_plot, calls estimate, publishes readings and assay_running.

    Every callback takes one lock, so the tick, the feed and the estimate answers never interleave
    under the multi threaded executor. Nothing waits for an estimate: its answer comes back in a
    callback, and the tick drops it after estimate_timeout.

    Example:
        ros2 run rover_bio_control assay_supervisor --ros-args \
            --params-file configs/bio/nodes/assay_supervisor.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("assay_supervisor", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        values = {name: float(read(name)) for name in NUMBERS}
        self._output_folder = str(read("output_folder"))
        NodeParameters.guard(
            self, NUMBERS, positive=tuple(NUMBERS), fixed=(*NUMBERS, "output_folder")
        )
        self._period = values["sample_period"]  # s
        self._tick = self._period / values["ticks_per_period"]  # s
        self._estimate_timeout = values["estimate_timeout"]  # s
        size = (int(values["plot.width_px"]), int(values["plot.height_px"]))
        self._renderer = PlotRenderer(*size, int(values["plot.dpi"]))
        self._sampler = Sampler(self._period)
        self._history = ReadingHistory()
        self._lock = threading.Lock()
        self._active_box = 0  # none until box_supervisor says
        self._claimed = False  # a goal is accepted or running
        self._goal = self._store = self._estimate = self._finished = None
        self._has_run = False
        self._connect(int(values["qos.feed_depth"]), int(values["qos.readings_depth"]))
        self._publish_running(False)

    def _connect(self, feed_depth, readings_depth):
        group = ReentrantCallbackGroup()
        feed_qos = QoSProfile(depth=feed_depth, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            CompressedImage, "feed", self.on_feed, feed_qos, callback_group=group
        )
        self.create_subscription(
            UInt8, "active_box", self.on_active_box, LATCHED, callback_group=group
        )
        self._running_pub = self.create_publisher(Bool, "assay_running", LATCHED)
        self._readings_pub = self.create_publisher(AssayReading, "readings", readings_depth)
        self._estimate_client = self.create_client(
            EstimateConcentration, "estimate", callback_group=group
        )
        self.create_service(GetAssayPlot, "assay_plot", self.on_plot_request, callback_group=group)
        self._run_server = ActionServer(
            self,
            AssayRun,
            "run_assay",
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.create_timer(self._tick, self.on_tick, callback_group=group)

    def destroy_node(self):
        """Say no run is going, then destroy the run_assay server too: Node.destroy_node leaves
        it in the graph. A latched True left behind would block every box switch."""
        self._publish_running(False)
        self._run_server.destroy()
        super().destroy_node()

    def on_feed(self, msg):
        """Keep the newest frame for the next sample."""
        with self._lock:
            self._sampler.on_frame(bytes(msg.data), stamp_seconds(msg.header.stamp))

    def on_active_box(self, msg):
        """Which box the feed shows, 0 while none is or the box is switching."""
        with self._lock:
            self._active_box = int(msg.data)

    def on_goal(self, _goal):
        """Accept a run only when none runs, a box is active and assay_model is up."""
        with self._lock:
            reason = self._refusal()
            if reason is None:
                self._claimed = True
                return GoalResponse.ACCEPT
        self.get_logger().warn(f"assay run rejected: {reason}")
        return GoalResponse.REJECT

    def _refusal(self):
        if self._claimed:
            return "a run is in progress"
        if self._active_box == 0:
            return "no active box"
        if not self._estimate_client.service_is_ready():
            return "assay model not available"
        return None

    async def execute(self, goal_handle):
        """Run until the operator cancels, then return the plot and the counts."""
        with self._lock:
            try:
                self._start_run(goal_handle)
            except Exception as error:  # any failure before the run starts frees the next goal
                return self._abort_start(goal_handle, error)
            finished = self._finished
        result = await finished
        goal_handle.canceled()
        return result

    def _start_run(self, goal_handle):
        self._history.clear()
        self._run_box = self._active_box  # a switch is refused during a run, so it stays
        self._store = RunStore.open(self._output_folder, self._run_box, time.time())
        self._goal, self._finished, self._has_run = goal_handle, Future(), True
        self._sampler.start(time.monotonic())
        self._publish_running(True)
        self.get_logger().info(f"assay run started in {self._store.folder}")

    def _abort_start(self, goal_handle, error):
        self.get_logger().error(f"assay run not started: {error}")
        self._goal = self._finished = None
        self._sampler.stop()
        self._claimed = False
        self._publish_running(False)
        goal_handle.abort()
        return AssayRun.Result()

    def on_tick(self):
        """End a cancelled run, drop a late estimate, and send the next sample when it is due.

        While active_box is not the run's box, a due sample is stale: frames of another box are
        never stored under this run.
        """
        with self._lock:
            if self._goal is None:
                return
            if self._goal.is_cancel_requested:
                self._finish_run()
                return
            now = time.monotonic()
            self._drop_late_estimate(now)
            frame = self._sampler.due(now, usable=self._active_box == self._run_box)
            if frame is not None:
                self._send(frame, now)

    def _drop_late_estimate(self, now):
        late = self._estimate
        if late is None or now - late.sent_at <= self._estimate_timeout:
            return
        self._estimate_client.remove_pending_request(late.future)
        self._estimate = None
        self._sampler.mark_done()
        self.get_logger().warn(
            f"estimate of the frame at {late.frame.stamp_s:.3f} s timed out, dropped"
        )

    def _send(self, frame, now):
        image = CompressedImage(format="jpeg", data=frame.jpeg)
        image.header.stamp = stamp_message(frame.stamp_s)
        request = EstimateConcentration.Request(box=self._run_box, frame=image)
        estimate = Estimate(self._estimate_client.call_async(request), now, frame)
        self._estimate = estimate
        self._sampler.mark_pending()
        estimate.future.add_done_callback(lambda _: self.on_estimate(estimate))

    def on_estimate(self, estimate):
        """Store and publish an answer, unless it came too late or after the run."""
        with self._lock:
            if self._estimate is not estimate or estimate.future.cancelled():
                return
            self._estimate = None
            self._sampler.mark_done()
            self._record(estimate.frame, estimate.future.result())

    def _record(self, frame, response):
        if response is None or not response.success:
            why = response.message if response else "no answer"
            self.get_logger().warn(f"estimate of the frame at {frame.stamp_s:.3f} s failed: {why}")
            self._store.add_frame_only(frame.stamp_s, frame.jpeg)
            return
        values = {tube.tube: tube.value for tube in response.tubes}
        self._store.add(frame.stamp_s, frame.jpeg, values)
        self._history.add(frame.stamp_s, values)
        reading = AssayReading(
            tubes=[TubeReadingMsg(tube=t, value=float(v)) for t, v in values.items()]
        )
        reading.header.stamp = stamp_message(frame.stamp_s)
        self._readings_pub.publish(reading)
        self._goal.publish_feedback(AssayRun.Feedback(latest=reading))

    def _finish_run(self):
        self._sampler.stop()
        self._estimate = None  # an answer still on its way is ignored
        png = self._renderer.render(self._history)
        self._store.save_plot(png)
        self._store.close()
        result = AssayRun.Result(
            plot=png_message(png, self.get_clock().now().to_msg()),
            sample_count=self._sampler.sample_count,
            stale_count=self._sampler.stale_count,
            saved_folder=str(self._store.folder),
        )
        self.get_logger().info(
            f"assay run ended: {result.sample_count} samples, {result.stale_count} stale, "
            f"saved in {result.saved_folder}"
        )
        self._finished.set_result(result)
        self._goal = None
        self._claimed = False
        self._publish_running(False)

    def on_plot_request(self, _request, response):
        """The plot of the current run, or of the last one."""
        with self._lock:
            if not self._has_run:
                response.success, response.message = False, "no run yet"
                return response
            png = self._renderer.render(self._history)
        response.success, response.message = True, "plot of the current or last run"
        response.plot = png_message(png, self.get_clock().now().to_msg())
        return response

    def _publish_running(self, running):
        self._running_pub.publish(Bool(data=running))


def main():
    NodeProcess.run(AssaySupervisorNode, make_executor=MultiThreadedExecutor)


if __name__ == "__main__":
    main()
