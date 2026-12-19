"""The parameter file of the bench node of rover_bench, from configs/bench/boards.yaml."""

import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.bench_parameters import BenchParameters  # noqa: E402
from rover_configs.command_mux_parameters import CommandMuxParameters  # noqa: E402
from rover_configs.config_error import ConfigError  # noqa: E402
from rover_configs.loader import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
ARM = ("wrist", "base", "shoulder", "elbow")


@pytest.fixture(scope="module")
def parameters():
    return BenchParameters(ConfigLoader(CONFIGS).load(), CONFIGS)


@pytest.fixture(scope="module")
def bench(parameters):
    return parameters.nodes()["bench"]


@pytest.fixture(scope="module")
def muxes():
    return CommandMuxParameters(ConfigLoader(CONFIGS).load(), CONFIGS).nodes()


def test_the_bench_names_its_action_service_and_timing(bench):
    assert bench["run_action"] == "bench/run"
    assert bench["stop_all_service"] == "bench/stop_all"
    assert bench["safety_brake_topic"] == "safety/brake"
    assert (bench["tick_period"], bench["restart_delay"]) == (0.02, 0.5)
    assert (bench["zero_frames"], bench["command_depth"]) == (25, 1)


def test_the_bench_lists_the_boards_in_the_order_of_the_buttons(bench):
    assert bench["boards"] == ["fl", "fr", "bl", "br", "wrist", "base", "shoulder", "elbow"]


def test_a_wheel_board_gets_the_boxes_of_its_class(bench):
    assert bench["fr.message"] == "stm32"
    assert bench["fr.seconds"] == 2.0
    assert bench["fr.boxes"] == ["motor1", "motor2"]
    assert bench["fr.motor1.unit"] == "duty"
    assert (bench["fr.motor1.max"], bench["fr.motor1.default"]) == (1.0, 0.2)
    assert (bench["fr.motor1.max_seconds"], bench["fr.motor2.max_seconds"]) == (5.0, 600.0)


def test_an_odrive_axis_gets_its_speed_box_and_the_numbers_that_start_it(bench):
    assert bench["shoulder.message"] == "odrive"
    assert bench["shoulder.boxes"] == ["input_velocity"]
    assert bench["shoulder.input_velocity.max"] == 0.5
    assert bench["odrive.closed_loop_state"] == 8
    assert (bench["odrive.velocity_mode"], bench["odrive.passthrough_input"]) == (2, 1)
    assert bench["odrive.mode_resend_period"] == 1.0
    assert bench["odrive.start_retry_period"] == 0.5
    assert bench["odrive.status_timeout"] == 0.5


@pytest.mark.parametrize("board", (*WHEELS, *ARM))
def test_the_bench_sends_where_the_mux_listens_and_reads_its_source(bench, muxes, board):
    mux = muxes[f"{board}_command_mux"]
    assert bench[f"{board}.command_topic"] == mux["bench_topic"] == f"hw/{board}/bench_command"
    assert bench[f"{board}.source_topic"] == mux["source_topic"] == f"hw/{board}/command_source"
    assert bench[f"{board}.state_topic"] == f"hw/{board}/state"


def test_a_bench_board_that_is_not_on_the_bus_is_refused(tmp_path):
    copy = tmp_path / "configs"
    shutil.copytree(CONFIGS, copy)
    path = copy / "bench" / "boards.yaml"
    forms = yaml.safe_load(path.read_text(encoding="utf-8"))
    forms["boards"].append("drill")
    path.write_text(yaml.safe_dump(forms), encoding="utf-8")
    with pytest.raises(ConfigError, match="drill"):
        BenchParameters(ConfigLoader(copy).load(), copy).nodes()


def test_a_box_without_max_seconds_is_refused(tmp_path):
    copy = tmp_path / "configs"
    shutil.copytree(CONFIGS, copy)
    path = copy / "bench" / "boards.yaml"
    forms = yaml.safe_load(path.read_text(encoding="utf-8"))
    del forms["classes"]["wrist"]["boxes"]["motor1"]["max_seconds"]
    path.write_text(yaml.safe_dump(forms), encoding="utf-8")
    with pytest.raises(ConfigError, match=r"wrist.*motor1.*max_seconds"):
        BenchParameters(ConfigLoader(copy).load(), copy).nodes()


def test_the_settings_of_the_node_come_from_the_file_alone(tmp_path):
    copy = tmp_path / "configs"
    shutil.copytree(CONFIGS, copy)
    path = copy / "bench" / "boards.yaml"
    forms = yaml.safe_load(path.read_text(encoding="utf-8"))
    forms["node"] = {
        "run_action": "bench/go",
        "stop_all_service": "bench/halt",
        "tick_period": 0.04,
        "restart_delay": 1,
    }
    path.write_text(yaml.safe_dump(forms), encoding="utf-8")
    found = BenchParameters(ConfigLoader(copy).load(), copy).nodes()["bench"]
    assert (found["run_action"], found["stop_all_service"]) == ("bench/go", "bench/halt")
    assert (found["tick_period"], found["restart_delay"]) == (0.04, 1.0)


@pytest.mark.parametrize("key", ("run_action", "stop_all_service", "tick_period", "restart_delay"))
def test_a_missing_setting_of_the_node_is_named(tmp_path, key):
    copy = tmp_path / "configs"
    shutil.copytree(CONFIGS, copy)
    path = copy / "bench" / "boards.yaml"
    forms = yaml.safe_load(path.read_text(encoding="utf-8"))
    del forms["node"][key]
    path.write_text(yaml.safe_dump(forms), encoding="utf-8")
    with pytest.raises(ConfigError, match=rf"bench/boards.yaml: node.{key} is missing"):
        BenchParameters(ConfigLoader(copy).load(), copy).nodes()
