"""The tuner's abort guard tolerates a short stall (the fit takes the processor, Unity hitches)."""

from types import SimpleNamespace

from rover_drive_control.tuning.run.tuning_run import TuningRun


class Io:
    def __init__(self):
        self.t, self.up, self.aborted = 0.0, True, None

    def now(self):
        return self.t

    def fresh(self):
        return self.up

    def request_brake(self):
        pass


def make():
    io = Io()
    run = TuningRun.__new__(TuningRun)
    run.io, run.joints, run.kind_joints = io, [], {}
    run.o = SimpleNamespace(sat_abort_time=1.0)
    run.sat_since, run.err_since, run.down_since = {}, {}, None
    run.running, run.t_phase = True, -10.0
    run.log = SimpleNamespace(d={}, last=lambda *_: 0.0)
    run.abort = lambda why: setattr(io, "aborted", why)
    return run, io


def test_a_stall_shorter_than_the_grace_does_not_abort():
    run, io = make()
    run.running, io.up = False, False
    for _ in range(5):
        io.t += 0.1
        assert run.guard()
    run.running, io.up = True, True
    assert run.guard() and io.aborted is None and run.down_since is None


def test_a_stall_longer_than_the_grace_aborts():
    run, io = make()
    run.running = False
    while io.aborted is None and io.t < 3:
        io.t += 0.1
        run.guard()
    assert io.aborted == "the drive is not running" and 1.0 < io.t < 1.5


def test_stale_feedback_longer_than_the_grace_aborts_with_its_own_reason():
    run, io = make()
    io.up = False
    while io.aborted is None and io.t < 3:
        io.t += 0.1
        run.guard()
    assert io.aborted == "feedback went stale"
