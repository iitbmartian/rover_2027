"""The steps of a panorama capture: turn, wait frame_period, keep the newest frame that arrived
after the wait began. Plain logic: the node passes in the frames and the time."""

from rover_bio_control.panorama_supervisor.capture_plan import CapturePlan

NO_FRAME = "no camera frame"


class CaptureSteps:
    """Runs a CapturePlan one tick at a time.

    Example:
        capture = CaptureSteps(plan, camera_timeout=1.0)
        capture.start(now)
        angle = capture.tick(now)  # rad to publish, or None
        capture.on_frame(jpeg, arrival)
    """

    def __init__(self, plan: CapturePlan, camera_timeout):
        self._plan = plan
        self._camera_timeout = float(camera_timeout)  # s, after frame_period
        self._frames = []
        self._newest = None  # (jpeg, arrival s)
        self._wait_start = None  # s, None until the step began
        self._running = False
        self._failed = ""

    @property
    def frames(self):
        """The kept frames, in capture order."""
        return tuple(self._frames)

    @property
    def frames_taken(self):
        return len(self._frames)

    @property
    def is_done(self):
        """True once every frame is kept, or after a failure or a cancel."""
        return not self._running

    @property
    def failed_message(self):
        """Why the capture failed, empty when it did not."""
        return self._failed

    def start(self, now):
        """Begin at step 0. now: s."""
        self._frames, self._wait_start, self._failed = [], None, ""
        self._running = True

    def on_frame(self, jpeg, arrival):
        """A camera frame that arrived at arrival s."""
        self._newest = (jpeg, arrival)

    def cancel(self):
        """Stop where it is; the frames kept so far stay."""
        self._running = False

    def tick(self, now):
        """Move on as far as now allows. Returns the pan angle in rad to publish, or None."""
        if not self._running:
            return None
        if self._wait_start is None:
            return self._begin_step(now)
        if now - self._wait_start < self._plan.frame_period:
            return None
        if self._newest is not None and self._newest[1] > self._wait_start:
            return self._keep(self._newest[0], now)
        if now - self._wait_start >= self._plan.frame_period + self._camera_timeout:
            self._failed, self._running = NO_FRAME, False
        return None

    def _begin_step(self, now):
        self._wait_start = now
        return self._plan.step_angle(len(self._frames))

    def _keep(self, jpeg, now):
        self._frames.append(jpeg)
        if len(self._frames) == self._plan.frame_count:
            self._running = False
            return None
        return self._begin_step(now)
