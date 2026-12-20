"""The parameter file of the command mux <board>_command_mux in front of every board node, from
configs/can/mux.yaml and boards.yaml."""

import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.command_mux_parameters import CommandMuxParameters  # noqa: E402
from rover_configs.config_error import ConfigError  # noqa: E402
from rover_configs.loader import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
ARM = ("wrist", "base", "gripper", "shoulder", "elbow")


@pytest.fixture(scope="module")
def parameters():
    return CommandMuxParameters(ConfigLoader(CONFIGS).load(), CONFIGS)


@pytest.fixture(scope="module")
def muxes(parameters):
    return parameters.nodes()


def test_every_board_gets_a_mux(muxes):
    assert set(muxes) == {f"{b}_command_mux" for b in (*WHEELS, *ARM)}


@pytest.mark.parametrize("board", (*WHEELS, *ARM))
def test_a_mux_picks_from_controls_and_bench_into_the_board_command(muxes, board):
    found = muxes[f"{board}_command_mux"]
    assert found["board"] == board
    assert found["controls_topic"] == f"hw/{board}/controls_command"
    assert found["bench_topic"] == f"hw/{board}/bench_command"
    assert found["source_topic"] == f"hw/{board}/command_source"
    assert found["command_topic"] == f"hw/{board}/command"
    assert found["command_depth"] == 1
    assert found["safety_brake_topic"] == "safety/brake"
    assert "brake_topic" not in found  # the mux sends the stop itself


def test_every_mux_gets_the_times_of_the_file(muxes):
    for found in muxes.values():
        assert (found["bench_hold"], found["check_period"]) == (0.5, 0.05)
        assert found["restart_delay"] == 0.5


def test_the_bench_sends_several_commands_within_the_hold(muxes):
    forms = yaml.safe_load((CONFIGS / "bench" / "boards.yaml").read_text(encoding="utf-8"))
    tick = forms["node"]["tick_period"]
    assert all(found["bench_hold"] >= 5 * tick for found in muxes.values())


@pytest.mark.parametrize("board", ARM)
def test_the_arm_sends_where_its_mux_listens(muxes, board):
    names = yaml.safe_load((CONFIGS / "arm" / "names.yaml").read_text(encoding="utf-8"))
    renamed = next(v[f"hw/{board}/command"] for v in names.values() if f"hw/{board}/command" in v)
    assert renamed == muxes[f"{board}_command_mux"]["controls_topic"]


class Edited:
    """A copy of configs/ whose can/mux.yaml is changed before the parameters are built."""

    def __init__(self, folder):
        self._root = folder / "configs"
        shutil.copytree(CONFIGS, self._root)
        self._path = self._root / "can" / "mux.yaml"
        self.values = yaml.safe_load(self._path.read_text(encoding="utf-8"))

    def muxes(self):
        self._path.write_text(yaml.safe_dump(self.values), encoding="utf-8")
        return CommandMuxParameters(ConfigLoader(self._root).load(), self._root).nodes()


def test_a_value_changed_in_the_file_alone_reaches_every_mux(tmp_path):
    edited = Edited(tmp_path)
    edited.values["bench_hold"] = 2  # a whole number is taken as seconds too
    edited.values["topics"]["bench"] = "bench/{board}/raw"
    found = edited.muxes()["wrist_command_mux"]
    assert (found["bench_hold"], found["bench_topic"]) == (2.0, "bench/wrist/raw")
    assert isinstance(found["bench_hold"], float)


@pytest.mark.parametrize("key", ("bench_hold", "check_period", "restart_delay", "topics"))
def test_a_missing_value_is_named_with_its_file(tmp_path, key):
    edited = Edited(tmp_path)
    del edited.values[key]
    with pytest.raises(ConfigError, match=rf"can/mux.yaml: {key}.* is missing"):
        edited.muxes()


@pytest.mark.parametrize("pattern", ("hw/fr/bench_command", "{board}/{board}/bench"))
def test_a_topic_needs_the_board_once(tmp_path, pattern):
    edited = Edited(tmp_path)
    edited.values["topics"]["bench"] = pattern
    with pytest.raises(ConfigError, match="topics.bench needs one"):
        edited.muxes()


def test_a_time_that_is_no_number_is_refused(tmp_path):
    edited = Edited(tmp_path)
    edited.values["bench_hold"] = "long"
    with pytest.raises(ConfigError, match="bench_hold must be float"):
        edited.muxes()


def test_the_message_pair_picks_the_mux_program(parameters):
    assert parameters.program_of("fr") == "stm32_command_mux"
    assert parameters.program_of("shoulder") == "odrive_command_mux"


def test_an_unknown_board_has_no_mux_program(parameters):
    with pytest.raises(ConfigError, match="drill"):
        parameters.program_of("drill")
