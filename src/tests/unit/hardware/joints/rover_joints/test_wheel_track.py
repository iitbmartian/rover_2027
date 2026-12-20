"""What a wheel's track knows from the raw frames of its board: the drive's count into a position
and a speed, the steering through its filter, and the limits and currents of every state."""

import math
from dataclasses import replace

import pytest
from builtin_interfaces.msg import Time
from rover_joints.calibration.wheel_calibration import MotorCalibration, WheelCalibration
from rover_joints.wheels.drive.drive_counter import DriveCounterSettings
from rover_joints.wheels.drive.speed_average import SpeedAverageSettings
from rover_joints.wheels.wheel_track import WheelTrack, WheelTrackSettings
from rover_msgs.msg import Stm32Encoder, Stm32Imu, Stm32MagneticEncoder, Stm32MotorState

pytestmark = pytest.mark.unit

TURN = 2.0 * math.pi
SETTINGS = WheelTrackSettings(drive=DriveCounterSettings(ticks_per_rev=1000.0))


def stamp(seconds):
    return Time(sec=int(seconds), nanosec=round((seconds % 1.0) * 1e9))


def motors(t, *, count=0, magnet=0, rate=0.0, limit1=0, limit2=0, board=None, steer_count=None):
    """The two motors of a state received at t seconds; the board's clock runs with t."""
    ms = float(round(t * 1000.0) % 64 if board is None else board)
    steer = Stm32MotorState(
        stamp=stamp(t),
        board_time=ms,
        board_time_range=64.0,
        encoder=Stm32Encoder(
            count=float((count if steer_count is None else steer_count) % 65536), range=65536.0
        ),
        magnetic_encoder=Stm32MagneticEncoder(count=float(magnet), range=4096.0),
        imu=Stm32Imu(gyro_rate=float(rate)),
        current=-0.5,
        limit1=limit1,
        limit2=limit2,
    )
    drive = Stm32MotorState(
        stamp=stamp(t),
        board_time=ms,
        board_time_range=64.0,
        encoder=Stm32Encoder(count=float(count % 65536), range=65536.0),
        magnetic_encoder=Stm32MagneticEncoder(count=math.nan, range=math.nan),
        imu=Stm32Imu(gyro_rate=math.nan),
        current=1.0,
    )
    return steer, drive


def run(track, steps, **values):
    """Feed one state every 10 ms; `values` may be functions of the step."""
    for i in range(steps):
        t = 10.0 + i * 0.010
        args = {k: v(i) if callable(v) else v for k, v in values.items()}
        track.take(t, *motors(t, **args), ready=True)


def test_the_drive_count_gives_a_position_and_a_speed():
    track = WheelTrack(SETTINGS)
    run(track, 11, count=lambda i: 10 * i)  # 1000 counts per turn, 10 counts per 10 ms
    assert track.position == pytest.approx(TURN * 100.0 / 1000.0)
    assert track.speed == pytest.approx(TURN)  # one turn per second


def test_the_drive_count_wraps_at_65536_without_a_jump():
    track = WheelTrack(SETTINGS)
    run(track, 11, count=lambda i: 65500 + 10 * i)
    assert track.position == pytest.approx(TURN * 100.0 / 1000.0)


def test_the_board_time_wraps_at_64_ms_and_the_speed_keeps_its_value():
    track = WheelTrack(SETTINGS)
    run(track, 30, count=lambda i: 10 * i)  # 290 ms: several wraps of the 6 bit clock
    assert track.speed == pytest.approx(TURN)


def test_the_steering_angle_is_the_magnet_angle_and_the_rate_the_sensor_rate():
    track = WheelTrack(SETTINGS)
    run(track, 30, magnet=1024, rate=0.0)  # a quarter turn left of the front
    assert track.angle == pytest.approx(math.pi / 2, abs=1e-3)
    assert abs(track.angle_rate) < 0.05


def test_a_steering_angle_past_half_a_turn_is_negative():
    track = WheelTrack(SETTINGS)
    run(track, 30, magnet=3072)  # three quarters: a quarter turn to the right
    assert track.angle == pytest.approx(-math.pi / 2, abs=1e-3)


def test_the_steering_angle_goes_on_past_180_deg_and_keeps_its_turn_after_a_lost_board():
    track, angles = WheelTrack(SETTINGS), []
    counts = 16128 / 4096  # quadrature counts per magnet count
    for i in range(100):  # from 158 deg on at 35 deg/s: the filter's own angle wraps at 180 deg
        t = 10.0 + i * 0.010
        magnet = 1800 + 4 * i
        track.take(t, *motors(t, magnet=magnet, steer_count=round(4 * i * counts)), ready=True)
        angles.append(track.angle)
    known = [a for a in angles if a is not None]
    assert (
        max(known) > math.pi
        and max(abs(b - a) for a, b in zip(known, known[1:], strict=False)) < 0.1
    )
    still = {"magnet": 1800 + 4 * 99, "steer_count": round(4 * 99 * counts)}
    track.take(11.0, *motors(11.0, **still), ready=False)
    assert track.angle is None
    for i in range(1, 21):
        track.take(11.0 + i * 0.010, *motors(11.0 + i * 0.010, **still), ready=True)
    assert track.angle == pytest.approx(still["magnet"] * TURN / 4096, abs=1e-3)


def test_the_steering_follows_a_turn_and_reports_its_rate():
    track = WheelTrack(SETTINGS)
    counts = 16128 / 4096  # quadrature counts per magnet count: both sensors see the same turn
    run(track, 100, magnet=lambda i: 1000 + 4 * i, steer_count=lambda i: round(4 * i * counts))
    assert track.angle is not None and track.angle > 1000 * TURN / 4096


def test_a_board_that_is_not_ready_or_unknown_gives_nothing_and_holds_the_position():
    track = WheelTrack(SETTINGS)
    run(track, 11, count=lambda i: 10 * i, magnet=512)
    position = track.position
    steer, drive = motors(10.2, count=110, magnet=512)
    track.take(10.2, steer, drive, ready=False)
    assert track.speed is None and track.angle is None
    assert track.position == pytest.approx(position)
    steer.magnetic_encoder.count = math.nan
    steer.board_time = math.nan
    drive.board_time = math.nan
    assert track.take(10.3, steer, drive, ready=True)
    assert track.speed is None and track.angle is None
    assert track.position == pytest.approx(position)


def test_a_state_of_the_same_sample_only_updates_limits_and_currents():
    track = WheelTrack(SETTINGS)
    run(track, 5, count=lambda i: 10 * i, magnet=512)
    angle, speed = track.angle, track.speed
    steer, drive = motors(10.040, count=999, magnet=2000, limit1=1)
    assert not track.take(10.040, steer, drive, ready=True)
    assert track.limit1 and not track.limit2
    assert (track.angle, track.speed) == (angle, speed)


def test_a_state_without_a_sample_time_updates_limits_and_currents_only():
    track = WheelTrack(SETTINGS)
    assert not track.take(None, *motors(10.0, limit2=1), ready=True)
    assert track.limit2 and track.speed is None and track.sample_time is None
    assert track.drive_current == 1.0 and track.steer_current == -0.5


def test_a_state_that_carries_a_new_steering_frame_only_leaves_the_drive_alone():
    track = WheelTrack(SETTINGS)
    run(track, 6, count=lambda i: 10 * i, magnet=512)
    position = track.position
    steer, drive = motors(10.060, count=60, magnet=520)
    drive.stamp = stamp(10.050)  # the drive frame of the last state, not a new one
    drive.board_time = 50.0 % 64
    drive.encoder.count = 50.0
    track.take(10.060, steer, drive, ready=True)
    assert track.position == pytest.approx(position)


def test_the_magnet_and_the_rate_are_known_while_frames_carry_them():
    track = WheelTrack(SETTINGS)
    run(track, 20, magnet=512, rate=0.1)
    assert track.magnet_ok and track.rate_ok
    steer, drive = motors(10.5, magnet=512, rate=math.nan)
    steer.magnetic_encoder.count = math.nan
    track.take(10.5, steer, drive, ready=True)
    assert not track.rate_ok


def test_a_new_setting_applies_while_the_track_runs_and_keeps_the_position():
    track = WheelTrack(SETTINGS)
    run(track, 11, count=lambda i: 10 * i)
    position = track.position
    track.configure(
        WheelTrackSettings(drive=DriveCounterSettings(ticks_per_rev=1000.0, max_gap=2.0))
    )
    assert track.position == position


def calibrated(**steer):
    calibration = WheelCalibration(
        steer=MotorCalibration(**steer), drive=MotorCalibration(quad_sign=-1)
    )
    return WheelTrack(replace(SETTINGS, calibration=calibration))


def test_the_calibration_gives_the_angle_from_the_zero_and_turns_the_drive_over():
    track = calibrated(magnet_zero=1024)
    run(track, 11, magnet=2048, count=lambda i: 10 * i, steer_count=0)
    assert track.angle == pytest.approx(math.pi / 2, abs=1e-3)
    assert track.position == pytest.approx(-TURN * 100.0 / 1000.0)


@pytest.mark.parametrize(
    "changed",
    [
        {"drive": MotorCalibration(quad_sign=1)},
        {"drive": MotorCalibration(quad_sign=-1, coupling=500.0)},
        {"steer": MotorCalibration(quad_sign=-1), "drive": MotorCalibration(quad_sign=-1)},
    ],
    ids=["drive sign", "coupling", "steering sign"],
)
def test_a_new_calibration_while_driving_does_not_jump_the_position(changed):
    track = calibrated()
    run(track, 11, count=lambda i: 3000 + 10 * i, steer_count=lambda i: 7000 + 5 * i)
    before = track.position
    track.configure(replace(SETTINGS, calibration=WheelCalibration(**changed)))
    assert track.position == before
    for i in range(1, 3):
        t = 10.1 + i * 0.010
        track.take(t, *motors(t, count=3100 + 10 * i, steer_count=7050 + 5 * i), ready=True)
    assert abs(track.position - before) < TURN * 25.0 / 1000.0


def test_sensors_that_disagree_keep_the_old_angle_a_while_and_go_on_from_the_magnet():
    track = WheelTrack(SETTINGS)
    seen, held = [], []
    for i in range(100):  # the encoder misses a move of 500 magnet counts
        t = 10.0 + i * 0.010
        track.take(t, *motors(t, magnet=0 if i < 20 else 500), ready=True)
        seen.append(track.angle)
        held += [track.angle] if track.disagrees else []
    assert track.disagreements == 1 and not track.disagrees and track.magnet_ok
    assert None not in seen and len(held) == 5 and len(set(held)) == 1
    assert track.angle == pytest.approx(500 * TURN / 4096, abs=1e-3)


@pytest.mark.parametrize("gap", [0.02, 5.0], ids=["not ready", "silent for long"])
def test_a_dropout_after_a_turn_is_no_disagreement_of_the_sensors(gap):
    track = WheelTrack(SETTINGS)
    counts = 16128 / 4096  # both sensors see the same turn
    turn = {"magnet": lambda i: 4 * i, "steer_count": lambda i: round(4 * i * counts)}
    run(track, 100, **turn)
    if gap < 1.0:
        track.take(11.0, *motors(11.0, magnet=400), ready=False)
    for i in range(60):  # the wheel was turned on by hand in the dropout
        t = 11.0 + gap + i * 0.010
        track.take(t, *motors(t, magnet=900, steer_count=round(900 * counts)), ready=True)
    assert not track.disagrees and track.angle == pytest.approx(900 * TURN / 4096, abs=1e-3)


@pytest.mark.parametrize("count", [40000, 12000, 65000])
def test_a_board_that_restarts_its_counter_is_no_motion_of_the_wheel(count):
    track = WheelTrack(SETTINGS)
    run(track, 100, count=count, magnet=512)
    position, speeds = track.position, []
    for i in range(130):  # frames come at once, 80 ms later the board says for 1 s it restarted
        t, told = 11.05 + i * 0.010, 8 <= i < 108
        if told:
            track.board_restarted()
        track.take(t, *motors(t, count=0, magnet=512), ready=not told)
        speeds.append(track.speed or 0.0)
    missed = 536 if count == 65000 else 0  # so close to the wrap a restart looks like a step
    assert abs(track.position - position) == pytest.approx(TURN * missed / 1000.0)
    assert missed or max(map(abs, speeds)) == 0.0
    assert not track.disagrees and track.angle == pytest.approx(math.pi / 4, abs=1e-3)


def coupled(counts_per_turn):
    drive = MotorCalibration(coupling=counts_per_turn)
    return WheelTrack(replace(SETTINGS, calibration=WheelCalibration(drive=drive)))


def test_a_steering_turn_is_not_read_as_driving_when_the_coupling_is_known():
    track = coupled(500.0)  # the drive count moves 500 per steering turn of 16128 counts
    # the steering turns half a turn while the wheel itself stands still
    run(track, 51, magnet=512, steer_count=lambda i: 8064 * i // 50, count=lambda i: 250 * i // 50)
    assert track.position == pytest.approx(0.0, abs=1e-9)
    assert abs(track.speed) < 0.05  # a count of rounding in the window, not driving


def test_without_the_coupling_the_same_steering_turn_reads_as_driving():
    track = coupled(0.0)
    run(track, 51, magnet=512, steer_count=lambda i: 8064 * i // 50, count=lambda i: 250 * i // 50)
    assert track.position == pytest.approx(TURN * 250.0 / 1000.0)


def test_the_coupling_keeps_the_driving_of_a_wheel_that_steers_at_the_same_time():
    track = coupled(500.0)
    run(
        track,
        51,
        magnet=512,
        steer_count=lambda i: 8064 * i // 50,
        count=lambda i: 250 * i // 50 + 100 * i // 50,  # 100 more counts: the wheel really turned
    )
    assert track.position == pytest.approx(TURN * 100.0 / 1000.0)


def test_the_steering_travel_goes_on_through_a_board_that_was_not_ready():
    track = coupled(500.0)
    run(track, 11, magnet=512, steer_count=lambda i: 160 * i, count=lambda i: 10 * i)
    steer, drive = motors(10.5, magnet=512, steer_count=1600, count=100)
    track.take(10.5, steer, drive, ready=False)
    before = track.position
    run_from = 10.6
    for i in range(1, 6):
        t = run_from + 0.01 * i
        track.take(t, *motors(t, magnet=512, steer_count=1600 + 160 * i, count=100 + 10 * i), True)
    assert abs(track.position - before) < TURN * 80.0 / 1000.0


def test_new_counts_per_turn_keep_the_position_of_the_wheel():
    track = WheelTrack(SETTINGS)
    run(track, 11, count=lambda i: 10 * i)
    position = track.position
    track.configure(WheelTrackSettings(drive=DriveCounterSettings(ticks_per_rev=2000.0)))
    assert track.position == pytest.approx(position)
    assert track._drive_angle == pytest.approx(position / 2.0)


AVERAGED = WheelTrackSettings(
    drive=DriveCounterSettings(
        ticks_per_rev=1000.0,
        average=SpeedAverageSettings(new_weight=0.05, weight_period=0.01),
    )
)


def test_the_averaged_speed_stays_flat_across_a_counter_wrap_and_the_board_clock_wraps():
    track = WheelTrack(AVERAGED)
    speeds, positions = [], []
    for i in range(300):  # 3 s at 10 ms: the board clock wraps every 64 ms, the count at 65536
        t = 10.0 + i * 0.010
        track.take(t, *motors(t, count=65000 + 10 * i), ready=True)  # 1 turn/s at 1000/turn
        speeds.append(track.speed)
        positions.append(track.position)
    flat = TURN
    assert all(s == pytest.approx(flat) for s in speeds[6:])
    assert positions[-1] == pytest.approx(
        TURN * 10.0 * 299 / 1000.0
    )  # the position is never averaged
    steps = [b - a for a, b in zip(positions, positions[1:], strict=False)]
    assert all(step == pytest.approx(TURN * 10.0 / 1000.0) for step in steps)


def test_the_average_is_weighted_by_the_board_time_that_passed_not_by_the_frames():
    track = WheelTrack(AVERAGED)
    for i in range(60):  # a steady 1 turn/s
        t = 10.0 + i * 0.010
        track.take(t, *motors(t, count=10 * i), ready=True)
    # then the wheel doubles its speed; two frames in three are lost
    count, t = 590, 10.59
    for _ in range(20):
        t, count = t + 0.030, count + 60
        track.take(t, *motors(t, count=count), ready=True)
    lost_frames = track.speed
    other = WheelTrack(AVERAGED)
    for i in range(60):
        t = 10.0 + i * 0.010
        other.take(t, *motors(t, count=10 * i), ready=True)
    count, t = 590, 10.59
    for _ in range(60):  # the same change with every frame there
        t, count = t + 0.010, count + 20
        other.take(t, *motors(t, count=count), ready=True)
    assert lost_frames == pytest.approx(other.speed, rel=1e-3)


def test_a_counter_that_starts_again_after_a_long_gap_is_no_jump_of_the_position():
    track = WheelTrack(AVERAGED)
    run(track, 11, count=lambda i: 10 * i)
    position = track.position
    steer, drive = motors(20.0, count=3)  # 10 s later, the count is somewhere else entirely
    track.take(20.0, steer, drive, ready=True)
    assert track.position == pytest.approx(position)
    assert track.speed is None  # no speed from a step that cannot be told
