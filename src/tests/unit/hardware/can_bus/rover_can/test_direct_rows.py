"""DirectRows: the machine checks of `rover can doctor` when no supervisor answers."""

import sys
from pathlib import Path

import pytest
import yaml
from fake_machine import FakeFiles, FakeRunner, ip_output

REPO = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
from rover_can_supervisor.doctor.can_doctor import CanDoctor  # noqa: E402
from rover_can_supervisor.doctor.direct_rows import DirectRows  # noqa: E402
from rover_configs import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

CAN = REPO / "src" / "hardware" / "can_bus" / "rover_can" / "config"
VALUES = yaml.safe_load((CAN / "can_supervisor.yaml").read_text())["can_supervisor"][
    "ros__parameters"
]
VALUES = {**VALUES, "driver_file": str(REPO / "configs" / "can" / "driver.yaml")}


def rows(runner):
    config = ConfigLoader(REPO / "configs").load()
    return DirectRows(config, CAN / "can_topics.yaml", VALUES, runner, FakeFiles()).rows()


def test_every_bus_and_the_machine_get_a_row_and_the_boards_are_unknown():
    names = [r.name.removeprefix("can_supervisor: ") for r in rows(FakeRunner())]
    assert names[0] == "bus can0"
    assert "bus can1" in names
    assert "board fr" in names
    assert names[-2:] == ["system", "overall"]


def test_the_doctor_checks_the_interface_and_says_the_supervisor_was_not_there():
    runner = FakeRunner(
        {"ip -json -details -statistics link show can0": (0, ip_output(bitrate=250000))}
    )
    found = CanDoctor("can_supervisor").verdicts(rows(runner), direct=True)
    texts = [v.text for v in found]
    assert any(t.startswith("can0: interface") and "bitrate is 250000" in t for t in texts)
    assert any(t.startswith("can_supervisor is not running") for t in texts)
    assert not any(t.startswith("board ") for t in texts)
    assert CanDoctor.exit_code(found) == 0  # a warning is no failure
