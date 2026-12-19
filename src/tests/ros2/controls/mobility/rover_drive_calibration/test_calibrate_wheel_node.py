"""calibrate_wheel against the real Bench and a fake wheel board that turns with the duty it gets:
a run turns only the named motor with the sign of the target's file and is recorded, every way a run
ends stops the motor, and the command writes a value only after a yes."""

import math
import shutil
import subprocess
from pathlib import Path

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from bench_process import BenchProcess
from configs_values import CONFIGS
from rover_configs import ConfigFiles
from rover_drive_calibration.runs.run_settings import RunSettings
from rover_drive_calibration.session.calibration_file import CalibrationFile
from rover_drive_calibration.session.rover_wheel import RoverWheel
from rover_drive_calibration.session.wheel_config import RUNS_FILE, WHEELS_FILE, WheelConfig
from rover_msgs.msg import Stm32BoardCommand, Stm32BoardState
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    NodeProcess,
    Probe,
    contract_problems,
    load_contract,
    settle,
    wait_for,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

pytestmark = pytest.mark.ros

WHEEL = "bl"  # its cmd_sign is -1
COMMAND = f"hw/{WHEEL}/bench_command"
PERIOD = 0.01  # s of the board
SPEED = 4000.0  # encoder counts per s at full duty
FILES = ConfigFiles(share=None, checkout=CONFIGS)


class Board(Probe):
    """The board node of one wheel behind its mux: both motors turn with their duty."""

    def __init__(self):
        super().__init__("fake_board")
        self.listen(COMMAND, Stm32BoardCommand, 5000)
        self.state = self.create_publisher(Stm32BoardState, f"hw/{WHEEL}/state", 100)
        self.effort = self.create_publisher(JointState, "mobility/effort_cmd", 10)
        self.brake = self.create_publisher(Bool, "safety/brake", LATCHED)
        self.counts, self.magnet = [0.0, 0.0], 1234.0
        self.end = math.inf  # encoder counts the steering can turn from where it starts
        self.pressed, self.silent = False, False
        self.create_timer(PERIOD, self._turn)

    def duty(self):
        """(motor1, motor2) of the newest command."""
        sent = self.messages(COMMAND)
        return (sent[-1].motor1.duty, sent[-1].motor2.duty) if sent else (0.0, 0.0)

    def largest(self):
        """The largest duty either motor was ever sent."""
        sent = self.messages(COMMAND)
        return [
            max((abs(getattr(m, n).duty) for m in sent), default=0.0) for n in ("motor1", "motor2")
        ]

    def _turn(self):
        for motor, duty in enumerate(self.duty()):
            moved = self.counts[motor] + SPEED * PERIOD * duty
            self.counts[motor] = moved if motor else min(max(moved, -self.end), self.end)
        if not self.silent:
            self.state.publish(self._message())

    def _message(self):
        msg = Stm32BoardState(board=WHEEL)
        for motor, state in enumerate((msg.motor1, msg.motor2)):
            state.stamp = self.get_clock().now().to_msg()
            state.encoder = float(round(self.counts[motor]) % 65536)
            state.magnet = (self.magnet + self.counts[0] * 4096 / 16128) % 4096 // 1.0
            state.board_time = state.rate = state.current = math.nan
            state.limit1, state.limit2 = int(self.pressed), 0
        return msg


class Rig:
    """The wheel under test and its board."""

    def __init__(self, folder):
        self.board = Board()
        self.node = rclpy.create_node("calibrate_wheel")
        values = yaml.safe_load(FILES.path(RUNS_FILE).read_text())["runs"]
        settings = RunSettings(**{**values, "record_folder": str(folder)})
        self.wheel = RoverWheel(self.node, WheelConfig.read(FILES, WHEEL), settings)

    def ready(self):
        """The Bench and the mux side know each other, and the board is heard."""
        wait_for(lambda: self.board.count_publishers(COMMAND) > 0, 10.0, "the Bench")
        wait_for(lambda: self.node.count_publishers(f"hw/{WHEEL}/state") > 0, 10.0, "the board")
        settle(0.5)

    def stopped(self):
        wait_for(lambda: self.board.duty() == (0.0, 0.0), 2.0, "the motor stopped")


@pytest.fixture
def rig(ros, tmp_path):
    made = Rig(tmp_path / "runs")
    with ros.running(made.board, made.node), NodeProcess(BenchProcess.argv(tmp_path)) as bench:
        made.ready()
        yield made
        assert bench.alive(), bench.output()


@pytest.mark.limit(60)
def test_a_run_longer_than_one_bench_request_turns_only_the_named_motor(rig, tmp_path):
    ok, why = rig.wheel.run("steer", 0.1, 3.0)  # hold is 2 s
    assert ok and why == "the time is over"
    rig.stopped()
    steer, drive = rig.board.largest()
    assert steer == pytest.approx(0.1) and drive == 0.0
    assert rig.board.counts[0] == pytest.approx(-3.0 * 0.1 * SPEED, rel=0.15)  # cmd_sign is -1
    (record,) = (tmp_path / "runs").glob("*.yaml")
    assert yaml.safe_load(record.read_text())["seconds"] == pytest.approx(3.0, abs=0.5)
    ok, _, values = rig.wheel.calibrate("steer", "sign")
    assert ok and values == {"magnet_sign": -1, "quad_sign": -1}


@pytest.mark.limit(60)
def test_the_node_uses_the_topics_of_its_contract(rig):
    share = Path(get_package_share_directory("rover_drive_calibration"))
    contract = load_contract(share / "contract.yaml", on=(WHEEL,))
    assert contract_problems(rig.board, contract, ["calibrate_wheel"]) == []


@pytest.mark.limit(60)
def test_a_run_until_the_end_ends_when_the_steering_stops_turning(rig):
    rig.board.end = 300.0
    ok, why = rig.wheel.run("steer", 0.2, 20.0, True)
    assert ok and why == "the motor stopped turning"
    rig.stopped()


@pytest.mark.limit(60)
def test_the_brake_a_limit_switch_and_a_silent_board_end_a_run(rig):
    for name, change, word, good in (
        ("pressed", lambda: setattr(rig.board, "pressed", True), "limit switch", True),
        ("silent", lambda: setattr(rig.board, "silent", True), "silent", False),
        ("brake", lambda: rig.board.brake.publish(Bool(data=True)), "brake", False),
    ):
        timer = rig.board.create_timer(1.0, change)
        ok, why = rig.wheel.run("drive", 0.1, 10.0)
        rig.board.destroy_timer(timer)
        assert ok is good and word in why, (name, why)
        rig.stopped()
        rig.board.silent = False
        settle(0.2)


@pytest.mark.limit(60)
def test_nothing_turns_while_the_rover_is_driven_or_the_board_is_silent(rig):
    rig.board.effort.publish(JointState(name=["fl_drive"], effort=[0.5]))
    settle(0.2)
    ok, why = rig.wheel.run("steer", 0.1, 1.0)
    assert not ok and "driven" in why
    rig.board.silent = True
    settle(1.0)
    ok, why = rig.wheel.run("steer", 0.1, 1.0)
    assert not ok and "no data" in why
    assert rig.board.largest() == [0.0, 0.0]


def command(configs, words, answers):
    """One call of the installed program. Returns (exit code, output)."""
    prefix = Path(get_package_prefix("rover_drive_calibration"))
    program = prefix / "lib" / "rover_drive_calibration" / "calibrate_wheel"
    done = subprocess.run(
        [str(program), *words, "--configs", str(configs)],
        input=answers,
        capture_output=True,
        text=True,
        timeout=40,
    )
    return done.returncode, done.stdout + done.stderr


@pytest.fixture
def configs(tmp_path):
    return shutil.copytree(CONFIGS, tmp_path / "configs")


@pytest.mark.limit(90)
def test_the_command_writes_the_zero_only_after_a_yes(ros, configs):
    board = Board()
    path = ConfigFiles(share=None, checkout=configs).path(WHEELS_FILE)
    before = path.read_text()
    with ros.running(board):
        code, output = command(configs, [WHEEL, "steer", "zero"], "\nn\n")
        assert code == 0 and "magnet_zero" in output and path.read_text() == before, output
        code, output = command(configs, [WHEEL, "steer", "zero"], "\ny\nn\n")
        assert code == 0, output
    found = CalibrationFile(path).values(WHEEL, "steer")
    sign = found["magnet_sign"]
    assert found["magnet_zero"] == (sign * 1234) % 4096 and found["status"] == "unverified"


@pytest.mark.limit(60)
def test_a_command_without_the_rover_says_so_and_writes_nothing(ros, configs):
    path = ConfigFiles(share=None, checkout=configs).path(WHEELS_FILE)
    before = path.read_text()
    code, output = command(configs, [WHEEL, "steer", "zero"], "\n")
    assert code == 1 and "is its board running" in output
    code, output = command(configs, [WHEEL, "steer", "zero"], "")
    assert code == 1 and "nothing written" in output and path.read_text() == before
