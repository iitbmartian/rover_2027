"""CaptureWorker and StreamKeeper with fake captures: retry, reopen, hangs and releases."""

import threading

import pytest
from rover_cameras.capture.stream_keeper import StreamKeeper
from rover_cameras.capture.worker import CaptureWorker
from rover_test_utils import wait_for

pytestmark = pytest.mark.unit


class Capture:
    """Gives `good` frames, then fails. `gate` set means read hangs until it opens."""

    def __init__(self, good=10**9, gate=None):
        self.good, self.gate, self.released, self.reads = good, gate, False, 0

    def read(self):
        if self.gate is not None:
            self.gate.wait()
        self.reads += 1
        threading.Event().wait(0.001)
        return (True, self.reads) if self.reads <= self.good else (False, None)

    def release(self):
        self.released = True


@pytest.fixture
def started():
    workers = []

    def make(open_capture, **kw):
        worker = CaptureWorker(open_capture, **{"retry_period": 0.01, "max_failures": 3, **kw})
        workers.append(worker)
        worker.start()
        return worker

    yield make
    for worker in workers:
        worker.stop()
        worker.thread.join(timeout=2)


def test_frames_are_numbered_and_the_capture_is_released_on_stop(started):
    capture = Capture()
    worker = started(lambda: capture)
    wait_for(lambda: worker.latest()[0] >= 3, 5, "frames")
    assert worker.error == ""
    worker.stop()
    worker.thread.join(timeout=2)
    assert capture.released


def test_a_camera_that_is_down_at_start_is_retried(started):
    attempts = []

    def open_capture():
        attempts.append(1)
        if len(attempts) < 3:
            raise RuntimeError("unreachable")
        return Capture()

    worker = started(open_capture)
    wait_for(lambda: worker.latest()[0] > 0, 5, "a frame after two failed opens")


def test_failed_reads_reopen_the_stream(started):
    opened = []
    worker = started(lambda: opened.append(Capture(good=2)) or opened[-1])
    wait_for(lambda: len(opened) >= 3, 5, "reopens")
    assert opened[0].released and opened[1].released
    assert worker.latest()[0] >= 4


def test_a_hung_read_is_abandoned_and_only_its_own_thread_releases_it(started):
    gate = threading.Event()
    captures = [Capture(gate=gate), Capture()]

    keeper = StreamKeeper(
        lambda: CaptureWorker(lambda: captures.pop(0), 0.01, 3),
        open_timeout=5.0,
        read_timeout=0.1,
        max_abandoned=3,
    )
    hung, stuck_capture = keeper.worker, captures
    wait_for(lambda: keeper.check(), 5, "the swap")
    assert "read hangs" in keeper.problem
    wait_for(lambda: keeper.latest()[0] > 0, 5, "frames from the new worker")
    assert hung.thread.is_alive()  # still inside read, nothing released under it
    gate.set()
    hung.thread.join(timeout=2)
    assert not hung.thread.is_alive()
    assert stuck_capture == []
    keeper.close()


def test_hung_threads_do_not_pile_up():
    gate = threading.Event()
    made = []

    def make():
        made.append(CaptureWorker(lambda: Capture(gate=gate), 0.01, 3))
        return made[-1]

    keeper = StreamKeeper(make, open_timeout=5.0, read_timeout=0.05, max_abandoned=2)
    for _ in range(100):
        keeper.check()
        threading.Event().wait(0.01)
    assert len(made) == 3  # the first and two replacements
    gate.set()
    keeper.close()
