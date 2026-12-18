"""mobility/run_motor and mobility/calibrate of wheel_boards against fake board topics: only the
named motor moves, the run is recorded and ends, and a fit reads the samples."""

import struct
from pathlib import Path

import pytest
import rclpy
import yaml
from rover_configs import ConfigFiles
from rover_drive_control.boards.wheel_boards_node import WheelBoardsNode
from rover_drive_control.calibration.calibrate_wheel import RoverServices
from rover_drive_control.calibration.calibration_file import CalibrationFile
from rover_drive_control.calibration.calibration_session import CalibrationSession, Request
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
    wait_for(
        lambda: rig.last_duty("fl") == pytest.approx((-0.15, 0.0)), 5, "the duty"
    )  # fl_steer cmd_sign is -1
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
def test_the_brake_ends_a_run(bench):
    rig, run, _ = bench
    assert call(run, request(duration=10.0)).success
    wait_for(
        lambda: rig.last_duty("fl") == pytest.approx((-0.15, 0.0)), 5, "the duty"
    )  # fl_steer cmd_sign is -1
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
