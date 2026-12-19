"""mobility/run_motor and mobility/calibrate of wheel_boards against fake board topics: only the
named motor moves, the run is recorded and ends, and a fit reads the samples."""

import struct
from pathlib import Path

import pytest
import rclpy
import yaml
from rclpy.duration import Duration
from rover_configs import ConfigFiles
from rover_drive_control.boards.wheel_boards_node import WheelBoardsNode
from rover_drive_control.calibration.calibrate_wheel import RoverServices
from rover_drive_control.calibration.calibration_file import CalibrationFile
from rover_drive_control.calibration.calibration_session import CalibrationSession, Request
from rover_drive_control.calibration.harmonic_correction import HarmonicCorrection
from rover_msgs.srv import CalibrateWheel, RunMotor
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import file_overrides, settle, wait_for
from std_msgs.msg import Bool
from wheel_boards_rig import BoardsRig

pytestmark = pytest.mark.ros

REAL_DRIVE = ConfigFiles().path("mobility/targets/real_drive.yaml")


@pytest.fixture
def bench(ros, tmp_path):
    rig = BoardsRig()
    overrides = file_overrides("wheel_boards", REAL_DRIVE, **{"run.record_folder": str(tmp_path)})
    node = WheelBoardsNode(parameter_overrides=overrides)
    run = rig.probe.create_client(RunMotor, "mobility/run_motor")
    calibrate = rig.probe.create_client(CalibrateWheel, "mobility/calibrate")
    try:
        with ros.running(rig.probe, node):
            rig.report()
            wait_for(
                lambda: run.service_is_ready() and calibrate.service_is_ready(), 10, "services"
            )
            wait_for(lambda: all(rig.commands(w) for w in WHEELS), 10, "zero commands")
            yield rig, run, calibrate
    finally:
        node.destroy_node()


def call(client, request):
    future = client.call_async(request)
    wait_for(future.done, 10, "an answer")
    return future.result()


def request(**values):
    fields = {"wheel": "fl", "motor": 1, "duty": 0.15, "duration": 1.0, "confirm": True, **values}
    return RunMotor.Request(**fields)


def feed(rig, magnet, count=0):
    steer = struct.pack("<BbHHh", 0, 0, count, magnet, 0)
    drive = struct.pack("<BbHHh", 0, 0, 0, 0xFFFF, -32768)
    rig.motor_frames("fl", steer, drive)


@pytest.mark.limit(60)
def test_only_the_named_motor_moves_and_the_run_ends_and_is_recorded(bench):
    rig, run, _ = bench
    answer = call(run, request())
    assert answer.success, answer.message
    wait_for(lambda: rig.last_duty("fl") == pytest.approx((0.15, 0.0)), 5, "the duty")
    assert all(rig.last_duty(w) == (0.0, 0.0) for w in WHEELS if w != "fl")
    for i in range(10):
        feed(rig, 100 + 10 * i, 40 * i)
        settle(0.02)
    wait_for(lambda: rig.last_duty("fl") == (0.0, 0.0), 5, "the end of the run")
    record = Path(answer.record)
    assert len(record.read_text().splitlines()) == 11
    assert yaml.safe_load(record.with_suffix(".yaml").read_text())["magnet_counts"] == 90


@pytest.mark.limit(60)
def test_a_run_without_confirm_is_refused_and_nothing_moves(bench):
    rig, run, _ = bench
    answer = call(run, request(confirm=False))
    assert not answer.success and "confirm" in answer.message
    settle(0.2)
    assert rig.last_duty("fl") == (0.0, 0.0)


@pytest.mark.limit(60)
def test_a_request_read_after_it_expired_moves_nothing(bench):
    rig, run, _ = bench
    now = rig.probe.get_clock().now()
    late = call(run, request(expires=(now - Duration(seconds=0.5)).to_msg()))
    assert not late.success and "too late" in late.message
    settle(0.2)
    assert rig.last_duty("fl") == (0.0, 0.0)
    assert call(run, request(expires=(now + Duration(seconds=20.0)).to_msg())).success


@pytest.mark.limit(60)
def test_a_run_until_the_end_ends_when_the_motor_stops_turning(bench):
    rig, run, _ = bench
    answer = call(run, request(duration=10.0, until_end=True))
    assert answer.success, answer.message
    for i in range(50):
        rig.report()
        feed(rig, 100 + i, 20 * i)
        settle(0.02)
    assert rig.last_duty("fl") == pytest.approx((0.15, 0.0))
    for _ in range(70):
        rig.report()
        feed(rig, 150, 1000)
        settle(0.02)
    assert rig.last_duty("fl") == (0.0, 0.0)


@pytest.mark.limit(60)
def test_the_brake_ends_a_run(bench):
    rig, run, _ = bench
    assert call(run, request(duration=10.0)).success
    wait_for(lambda: rig.last_duty("fl") == pytest.approx((0.15, 0.0)), 5, "the duty")
    rig.brake.publish(Bool(data=True))
    wait_for(lambda: rig.last_duty("fl") == (0.0, 0.0), 5, "the brake")
    assert not call(run, request()).success


@pytest.mark.limit(60)
def test_the_zero_of_a_still_wheel_is_its_magnet_reading_and_nothing_is_written(bench):
    rig, _, calibrate = bench
    for _ in range(5):
        feed(rig, 319)
        settle(0.02)
    answer = call(calibrate, CalibrateWheel.Request(wheel="fl", motor=1, step="zero"))
    assert answer.success, answer.message
    assert yaml.safe_load(answer.values) == {"magnet_zero": 319}
    refused = call(calibrate, CalibrateWheel.Request(wheel="fl", motor=2, step="zero"))
    assert not refused.success and "drive" in refused.message


@pytest.mark.limit(60)
def test_calibrate_wheel_writes_the_zero_the_fake_board_sends_after_a_yes(bench, tmp_path):
    rig, _, _ = bench
    for _ in range(5):
        feed(rig, 1234)
        settle(0.02)
    path = tmp_path / "calibration.yaml"
    path.write_text(ConfigFiles().path("mobility/calibration.yaml").read_text())
    node = rclpy.create_node("calibrate_wheel")
    answers = iter(["", "y", "n"])
    try:
        session = CalibrationSession(
            RoverServices(node),
            CalibrationFile(path),
            lambda _: next(answers),
            lambda _: None,
            "2027-01-02",
        )
        assert session.do(Request("fl", "steer", "zero")) == 0
    finally:
        node.destroy_node()
    assert CalibrationFile(path).values("fl", "steer")["magnet_zero"] == 1234


def feed_fr(rig, magnet, steer_count, drive_count):
    steer = struct.pack("<BbHHh", 0, 0, steer_count % 65536, magnet, 0)
    drive = struct.pack("<BbHHh", 0, 0, drive_count % 65536, 0xFFFF, -32768)
    rig.motor_frames("fr", steer, drive)


@pytest.mark.limit(60)
def test_a_fitted_sign_leaves_the_targets_read_sign_to_be_applied_once(bench):
    rig, run, calibrate = bench  # fr_steer has read_sign -1 in the real rover's file
    assert call(run, request(wheel="fr", duration=1.0)).success
    for i in range(10):
        feed_fr(rig, 100 + 20 * i, 80 * i, 0)
        settle(0.02)
    wait_for(lambda: rig.last_duty("fr") == (0.0, 0.0), 5, "the end of the run")
    answer = call(calibrate, CalibrateWheel.Request(wheel="fr", motor=1, step="sign"))
    assert yaml.safe_load(answer.values) == {"magnet_sign": -1, "quad_sign": -1}


@pytest.mark.limit(60)
def test_counts_per_turn_leave_the_targets_read_scale_to_be_applied_once(bench):
    rig, _, calibrate = bench  # fr_drive has read_scale 1.9
    assert call(calibrate, CalibrateWheel.Request(wheel="fr", motor=2, step="mark")).success
    for i in range(11):
        feed_fr(rig, 0, 0, 100 * i)
        settle(0.02)
    answer = call(calibrate, CalibrateWheel.Request(wheel="fr", motor=2, step="turns", turns=1.0))
    assert yaml.safe_load(answer.values) == {"quad_counts_per_turn": pytest.approx(1900.0)}


@pytest.mark.limit(60)
def test_the_offset_is_how_much_further_the_magnet_turned_than_the_quadrature(bench):
    rig, _, calibrate = bench
    ask = CalibrateWheel.Request(wheel="fr", motor=1, step="mark")
    assert call(calibrate, ask).success
    for i in range(11):  # 1000 magnet counts beside 0.9 of the same turn in quadrature
        feed_fr(rig, 100 * i, round(90 * i * 16128 / 4096), 0)
        settle(0.02)
    answer = call(calibrate, CalibrateWheel.Request(wheel="fr", motor=1, step="offset"))
    assert answer.success, answer.message
    found = yaml.safe_load(answer.values)["magnet_to_quad_offset"]
    assert found == pytest.approx(100 * 360 / 4096, abs=0.1)
    drive = call(calibrate, CalibrateWheel.Request(wheel="fr", motor=2, step="offset"))
    assert not drive.success and "drive" in drive.message


@pytest.mark.limit(60)
def test_the_backlash_is_fitted_from_the_samples_and_becomes_a_live_value(bench):
    rig, _, calibrate = bench
    assert call(calibrate, CalibrateWheel.Request(wheel="fl", motor=1, step="mark")).success
    encoder = [*range(0, 2000, 100), *range(2000, 1000, -100), *range(1000, 2100, 100)]
    out = encoder[0]
    for count in encoder:  # 200 quadrature counts of play, about 4.5 degrees
        out = min(max(out, count - 100), count + 100)
        feed(rig, round(out * 4096 / 16128), count)
        settle(0.02)
    answer = call(calibrate, CalibrateWheel.Request(wheel="fl", motor=1, step="backlash"))
    assert answer.success, answer.message
    assert yaml.safe_load(answer.values)["backlash"] == pytest.approx(4.5, abs=2.5)
    drive = call(calibrate, CalibrateWheel.Request(wheel="fl", motor=2, step="backlash"))
    assert not drive.success and "drive" in drive.message


@pytest.mark.limit(60)
def test_every_board_is_told_its_steering_end_stop_without_any_duty(bench):
    rig, _, _ = bench
    wait_for(lambda: all(any(e[1] == 1 for e in rig.end_stops(w)) for w in WHEELS), 5, "told")
    zero, _, duty = [e for e in rig.end_stops("fl") if e[1] == 1][-1]
    assert zero == 65535 and duty == 0.0  # fl's calibration is not verified: the board's own zero
    wait_for(lambda: any(e[1] == -1 for e in rig.end_stops("fl")), 5, "a command without it")


@pytest.mark.limit(60)
def test_the_harmonics_are_fitted_since_the_mark_reported_and_become_a_live_value(bench, tmp_path):
    rig, _, calibrate = bench
    made = HarmonicCorrection(a1=60.0, b1=-30.0)
    ask = CalibrateWheel.Request(wheel="fl", motor=1, step="harmonics")
    assert call(calibrate, CalibrateWheel.Request(wheel="fl", motor=1, step="mark")).success
    assert not call(calibrate, ask).success  # nothing was turned yet
    turn = [*range(270), *range(270, 0, -1)] * 4
    for degrees in turn:
        raw = true = degrees * 4096 / 360
        for _ in range(60):
            raw = true + made.at(raw)
        feed(rig, round(raw) % 4096, round(degrees * 16128 / 360))
        settle(0.005)
    answer = call(calibrate, ask)
    assert answer.success, answer.message
    found = yaml.safe_load(answer.values)
    assert found["harmonic_a1"] == pytest.approx(60.0, abs=6.0)
    assert found["harmonic_b1"] == pytest.approx(-30.0, abs=6.0)
    assert Path(answer.message).parent == tmp_path and Path(answer.message).exists()
    drive = call(calibrate, CalibrateWheel.Request(wheel="fl", motor=2, step="harmonics"))
    assert not drive.success and "drive" in drive.message
