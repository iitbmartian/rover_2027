"""The board protocol and the rule that no servo ever takes a large step."""

import threading

import pytest
from fake_servo_board import FakeServoBoard
from rover_cameras.servo.board import BoardError, ServoBoard
from rover_cameras.servo.rig import ServoRig

pytestmark = pytest.mark.unit


@pytest.fixture
def boards():
    made = []

    def make(**kw):
        made.append(FakeServoBoard(**kw))
        return made[-1]

    yield make
    for board in made:
        board.close()


def rig(*fakes, max_step=5, timeout=1.0):
    clients = {
        f"cam{i}": ServoBoard("127.0.0.1", f.port, timeout) for i, f in enumerate(fakes, start=1)
    }
    return ServoRig(clients, max_step, step_delay=0.0)


def steps(fake):
    return [abs(to - start) for _, start, to in fake.moves]


def test_the_first_jog_starts_from_where_the_servo_really_is(boards):
    fake = boards(angle=140)  # left there by an earlier run
    jog = rig(fake).jog("cam1", 1, 2.0)
    assert (jog.success, jog.angle) == (True, 142)
    assert fake.moves == [(1, 140, 142)]


def test_a_large_jog_is_walked_in_small_steps(boards):
    fake = boards()
    jog = rig(fake).jog("cam1", 2, 45.0)
    assert jog.angle == 135 and fake.angles[2] == 135
    assert max(steps(fake)) <= 5 and len(steps(fake)) == 9


@pytest.mark.parametrize("delta,angle", [(1000.0, 180), (-1000.0, 0)])
def test_the_angle_stops_at_the_end_of_travel(boards, delta, angle):
    fake = boards()
    assert rig(fake).jog("cam1", 1, delta).angle == angle
    assert max(steps(fake)) <= 5


def test_a_board_without_the_angle_query_is_never_moved_blind(boards):
    fake = boards(legacy=True)
    jog = rig(fake).jog("cam1", 1, 2.0)
    assert not jog.success and jog.angle is None and fake.moves == []


@pytest.mark.parametrize(
    "camera,servo,delta", [("cam9", 1, 1.0), ("cam1", 3, 1.0), ("cam1", 1, float("nan"))]
)
def test_a_wrong_request_moves_nothing(boards, camera, servo, delta):
    fake = boards()
    assert not rig(fake).jog(camera, servo, delta).success
    assert fake.moves == []


def test_the_estop_refuses_a_jog_and_ends_one_that_runs(boards):
    fake = boards()
    assert not rig(fake).jog("cam1", 1, 30.0, stopped=lambda: True).success
    assert fake.moves == []
    jog = rig(fake).jog("cam1", 1, 30.0, stopped=lambda: len(fake.moves) >= 2)
    assert not jog.success and jog.angle == 100 and len(fake.moves) == 2


def test_a_silent_board_refuses_more_jogs_and_delays_no_other(boards):
    dead, alive = boards(silent=True), boards()
    both = rig(dead, alive, timeout=1.0)
    started = threading.Event()
    thread = threading.Thread(target=lambda: (started.set(), both.jog("cam1", 1, 2.0)))
    thread.start()
    started.wait()
    threading.Event().wait(0.1)
    assert both.jog("cam1", 1, 2.0).message == "cam1 is still moving"
    assert both.jog("cam2", 1, 2.0).success
    assert thread.is_alive()  # the dead board is still being waited for
    thread.join()


def test_read_gives_none_for_a_board_that_does_not_answer(boards):
    assert rig(boards(angle=33)).read("cam1", 1) == 33
    assert rig(boards(legacy=True)).read("cam1", 1) is None


def test_no_board_at_all_is_a_board_error():
    with pytest.raises(BoardError, match="does not answer"):
        ServoBoard("127.0.0.1", 1, 0.5).angle(1)


@pytest.mark.parametrize("answer", ["OK", "OK x", "OK 500"])
def test_a_reply_without_a_usable_angle_is_refused(monkeypatch, answer):
    board = ServoBoard("127.0.0.1", 1, 0.5)
    monkeypatch.setattr(board, "_request", lambda payload: answer)
    with pytest.raises(BoardError):
        board.angle(1)


@pytest.mark.parametrize("step", [0, 6, 90])
def test_the_step_cannot_be_raised_past_the_limit(step):
    with pytest.raises(ValueError):
        ServoRig({}, step, 0.0)
