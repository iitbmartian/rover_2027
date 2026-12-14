"""can_doctor_node: the files it reads, its wait for can/status and its fall back to the machine."""

from types import SimpleNamespace

import pytest
import yaml
from rover_can_supervisor.doctor import can_doctor_node

pytestmark = pytest.mark.unit

NODE = "can_supervisor"


def write(path, blocks):
    path.write_text(yaml.safe_dump(blocks), encoding="utf-8")
    return str(path)


@pytest.fixture
def files(tmp_path):
    """The names, supervisor and driver files of configs/can, as small copies."""
    return {
        "topics": write(
            tmp_path / "names.yaml", {NODE: {"ros__parameters": {"status_topic": "can/status"}}}
        ),
        "supervisor_params": write(
            tmp_path / "supervisor.yaml",
            {NODE: {"ros__parameters": {"doctor_wait": 0.5, "buses": ""}}},
        ),
        "can_params": write(tmp_path / "driver.yaml", {"can_bus": {"ros__parameters": {}}}),
    }


@pytest.fixture
def doctor(monkeypatch, files):
    """main() on the copied files; `seen` keeps what it passed on, `status` what can/status says."""
    seen = SimpleNamespace(status=None, direct=None, waited=None)

    def read_status(topic, wait):
        seen.waited = (topic, wait)
        return seen.status

    class Rows:
        def __init__(self, config, names, values, runner, disk):
            seen.direct = (names, values)

        def rows(self):
            return ["machine rows"]

    class Doctor:
        def __init__(self, node):
            seen.node = node

        def verdicts(self, rows, direct):
            seen.verdicts = (rows, direct)
            return []

        def lines(self, verdicts):
            return ["PASS checked"]

        def exit_code(self, verdicts):
            return 0

    monkeypatch.setattr(can_doctor_node.LaunchFiles, "can_file", staticmethod(files.__getitem__))
    monkeypatch.setattr(can_doctor_node, "read_status", read_status)
    monkeypatch.setattr(can_doctor_node, "DirectRows", Rows)
    monkeypatch.setattr(can_doctor_node, "ConfigLoader", lambda: SimpleNamespace(load=dict))
    monkeypatch.setattr(can_doctor_node, "CanDoctor", Doctor)
    return seen


def test_settings_are_the_block_of_the_node(files):
    values = can_doctor_node.settings_values(files["supervisor_params"], NODE)
    assert values == {"doctor_wait": 0.5, "buses": ""}


def test_the_status_of_a_running_supervisor_is_used(doctor, capsys):
    doctor.status = ["status rows"]
    with pytest.raises(SystemExit) as stop:
        can_doctor_node.main()
    assert stop.value.code == 0
    assert doctor.waited == ("can/status", 0.5)
    assert doctor.node == NODE
    assert doctor.verdicts == (["status rows"], False)
    assert doctor.direct is None
    assert "PASS checked" in capsys.readouterr().out


def test_without_a_supervisor_the_machine_is_checked_directly(doctor, files):
    with pytest.raises(SystemExit):
        can_doctor_node.main()
    names, values = doctor.direct
    assert names == files["topics"]
    assert values["driver_file"] == files["can_params"]
    assert values["doctor_wait"] == 0.5
    assert doctor.verdicts == (["machine rows"], True)


def test_reading_the_status_stops_at_the_wait(monkeypatch):
    calls = []

    class Listener:
        def __init__(self, topic):
            calls.append(topic)
            self.rows = None

        def destroy_node(self):
            calls.append("destroyed")

    monkeypatch.setattr(can_doctor_node, "StatusListener", Listener)
    monkeypatch.setattr(can_doctor_node.rclpy, "init", lambda: calls.append("init"))
    monkeypatch.setattr(can_doctor_node.rclpy, "shutdown", lambda: calls.append("shutdown"))
    monkeypatch.setattr(
        can_doctor_node.rclpy, "spin_once", lambda node, timeout_sec: calls.append("spin")
    )
    assert can_doctor_node.read_status("can/status", 0.0) is None
    assert calls == ["init", "can/status", "destroyed", "shutdown"]


def test_the_listener_keeps_the_newest_status(monkeypatch):
    rows = []
    monkeypatch.setattr(can_doctor_node.StatusRows, "of", lambda message: rows.append(message) or 7)
    listener = can_doctor_node.StatusListener.__new__(can_doctor_node.StatusListener)
    listener._on_status("message")
    assert (listener.rows, rows) == (7, ["message"])
