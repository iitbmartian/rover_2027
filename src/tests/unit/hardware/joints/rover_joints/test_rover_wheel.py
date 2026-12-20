"""RoverWheel: a run that lives through lost board data, and a stop that nothing restarts. The
Bench, the board and the clock are stand-ins; a sleep of the wheel moves the clock and the board."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from rover_configs import ConfigFiles
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.session import rover_wheel
from rover_joints.calibration.session.rover_wheel import RoverWheel
from rover_joints.calibration.session.wheel_config import WheelConfig

pytestmark = pytest.mark.unit

SPEED = 1000.0  # encoder counts per s while the motor turns
RETRY = 60.0  # s, runs.yaml


class Rig:
    """The world around a RoverWheel. gaps: [(from, to)] of the clock without board data; at: {time:
    what happens then}; end: the count at which the steering is stopped by its end."""

    def __init__(self, monkeypatch, tmp_path, gaps=(), end=float("inf")):
        self.now, self.gaps, self.end, self.at = 100.0, list(gaps), end, {}
        self.count, self.turning, self.limit = 0.0, False, 0
        self.starts, self.stops, self.waited = [], 0, []
        monkeypatch.setattr(rover_wheel, "BenchMotor", lambda *_: self)
        monkeypatch.setattr(
            rover_wheel, "time", SimpleNamespace(monotonic=lambda: self.now, sleep=self._sleep)
        )
        config = WheelConfig.read(ConfigFiles(share=None), "fl")
        runs = replace(config.runs, record_folder=str(tmp_path), retry_seconds=RETRY)
        node = SimpleNamespace(create_subscription=lambda *_: None)
        self.wheel = RoverWheel(node, replace(config, runs=runs))
        self._sleep(0.02)

    # the Bench
    def start(self, board, motor, duty):
        self.starts.append(self.now)
        self.turning = True

    def step(self):
        return ""

    def stop(self):
        self.stops += 1
        self.turning = False

    # the clock and the board
    def _sleep(self, seconds):
        self.now += seconds
        if self.turning:
            self.count = min(self.end, self.count + SPEED * seconds)
        for when in [when for when in self.at if when <= self.now]:
            self.at.pop(when)()
        if not any(start <= self.now < stop for start, stop in self.gaps):
            motor = self._motor()
            self.wheel.on_state(SimpleNamespace(motor1=motor, motor2=motor))
        if getattr(self.wheel, "waiting", ""):
            self.waited.append(self.wheel.waiting)

    def _motor(self):
        return SimpleNamespace(
            stamp=SimpleNamespace(sec=int(self.now), nanosec=round(self.now % 1 * 1e9)),
            encoder=SimpleNamespace(count=self.count % 65536),
            magnetic_encoder=SimpleNamespace(count=0.0),
            imu=SimpleNamespace(gyro_rate=0.0),
            board_time=0.0, current=0.0, limit1=self.limit, limit2=0,
        )  # fmt: skip


@pytest.fixture
def rig(monkeypatch, tmp_path):
    return lambda **world: Rig(monkeypatch, tmp_path, **world)


def test_a_run_goes_on_after_lost_data_for_the_time_it_had_left(rig):
    world = rig(gaps=[(101.0, 111.0)])
    assert world.wheel.run("steer", 0.1, 4.0) == (True, "the time is over")
    assert len(world.starts) == 2 and world.starts[1] == pytest.approx(111.0, abs=0.1)
    assert world.now == pytest.approx(111.0 + 2.5, abs=0.2)  # 1.5 s had run before the gap was seen
    assert not world.turning


def test_the_motor_stands_while_the_data_is_lost_and_the_window_can_say_so(rig):
    world = rig(gaps=[(101.0, 111.0)])
    seen = []
    world.at[105.0] = lambda: seen.append(world.turning)
    world.wheel.run("steer", 0.1, 4.0)
    assert seen == [False]
    assert "no data from fl" in world.waited[0] and world.wheel.waiting == ""


def test_data_that_stays_away_for_a_minute_ends_the_run(rig):
    world = rig(gaps=[(101.0, 1000.0)])
    ok, why = world.wheel.run("steer", 0.1, 4.0)
    assert not ok and why == "fl sent no data for 60 s: is its board running?"
    assert world.now == pytest.approx(161.5, abs=0.2) and len(world.starts) == 1
    assert not world.turning


def test_the_minute_is_for_all_the_gaps_of_a_run_together(rig):
    gaps = [(101.0 + 25 * k, 121.0 + 25 * k) for k in range(8)]  # 5 s of data between
    world = rig(gaps=gaps)
    ok, why = world.wheel.run("steer", 0.1, 100.0)
    assert not ok and "no data for 60 s" in why
    assert world.now < 190.0


def test_a_board_that_is_silent_at_the_start_is_waited_for(rig):
    world = rig(gaps=[(100.0, 110.0)])
    assert world.wheel.run("steer", 0.1, 1.0)[0]
    assert world.starts == [pytest.approx(110.0, abs=0.1)]


def test_a_gap_is_not_taken_for_the_end_of_the_travel(rig):
    world = rig(gaps=[(101.0, 111.0)], end=6000.0)
    assert world.wheel.run("steer", 0.4, 30.0, until_end=True) == (
        True,
        "the motor stopped turning",
    )
    assert world.count == 6000.0


def test_a_limit_switch_pressed_in_the_gap_ends_the_run_without_another_start(rig):
    world = rig(gaps=[(101.0, 111.0)])
    world.at[101.2] = lambda: setattr(world, "limit", 1)
    assert world.wheel.run("steer", 0.4, 30.0) == (True, "a limit switch was pressed")
    assert len(world.starts) == 1


@pytest.mark.parametrize("gaps", [[], [(101.0, 111.0)]], ids=["turning", "waiting for data"])
def test_a_stop_ends_the_run_and_no_later_run_of_the_step_starts(rig, gaps):
    world = rig(gaps=gaps)
    world.at[103.0] = world.wheel.stop
    assert world.wheel.run("steer", 0.4, 30.0, until_end=True) == (False, "stopped")
    assert world.now == pytest.approx(103.0, abs=0.1)
    assert world.wheel.run("steer", -0.4, 30.0) == (False, "stopped")  # the next pass of a sweep
    assert len(world.starts) == 1 and not world.turning


def test_the_next_step_runs_again_after_a_stop(rig):
    world = rig()
    world.wheel.stop()
    world.wheel.begin()
    assert world.wheel.run("steer", 0.1, 1.0)[0]


def test_a_drive_that_starts_during_the_gap_keeps_the_motor_still(rig):
    world = rig(gaps=[(101.0, 111.0)])
    world.at[110.9] = lambda: world.wheel.on_effort(SimpleNamespace(effort=[0.5]))
    ok, why = world.wheel.run("steer", 0.1, 4.0)
    assert not ok and "being driven" in why and len(world.starts) == 1


def test_a_rest_goes_on_after_lost_data_and_gives_up_after_a_minute(rig):
    world = rig(gaps=[(101.0, 111.0)])
    samples = world.wheel.watch(3.0)
    assert world.now == pytest.approx(112.5, abs=0.2) and len(samples) > 100
    world.gaps = [(world.now, 1000.0)]
    with pytest.raises(FitError, match="no data for 60 s"):
        world.wheel.watch(3.0)


def test_the_zero_waits_for_lost_data_and_a_stop_ends_the_wait(rig):
    world = rig(gaps=[(100.5, 110.0)])
    world.now = 101.5
    assert world.wheel.fit("zero").steer == {"magnet_zero": 0}
    world.gaps = [(world.now, 1000.0)]
    world.at[world.now + 5.0] = world.wheel.stop
    with pytest.raises(FitError, match="stopped"):
        world.wheel.fit("zero")
