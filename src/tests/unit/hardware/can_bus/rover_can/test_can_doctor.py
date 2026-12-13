"""CanDoctor: the checklist of `rover can doctor`, from the rows of can/status."""

import pytest
from fake_machine import FakeFiles, FakeRunner, ip_output
from rover_can_supervisor.collectors.interface import InterfaceCollector, InterfaceExpectation
from rover_can_supervisor.collectors.power import PowerCollector
from rover_can_supervisor.doctor.can_doctor import CanDoctor
from rover_can_supervisor.status.can_summary import CanSummary
from rover_can_supervisor.status.readings import Report, SystemReading
from supervisor_readings import board, bus, health

pytestmark = pytest.mark.unit

DOCTOR = CanDoctor("can_supervisor")
SETUP = "sudo setup_can.sh"


def verdicts(*buses, system=None, direct=False):
    rows = CanSummary("can_supervisor").rows(buses, system, "")
    return DOCTOR.verdicts(rows, direct)


def find(found, start):
    return [v for v in found if v.text.startswith(start)]


def test_a_healthy_system_passes_every_check():
    found = verdicts(bus("can0", ["fr", "fl"]), bus("can1", ["wrist"]), system=SystemReading())
    assert {v.level for v in found} == {"PASS"}
    assert DOCTOR.exit_code(found) == 0
    texts = [v.text for v in found]
    assert "can0: driver active" in texts
    assert "can0: manager alive" in texts
    assert "board fr: healthy, 50.0 Hz" in texts


def test_a_lost_board_fails_with_a_hint():
    lost = board("wrist", "lost", in_state=3.0, reason="no frame for 1 s")
    found = verdicts(bus("can1", ["wrist"], health=health(lost)))
    [verdict] = find(found, "board wrist")
    assert (verdict.level, verdict.text) == ("FAIL", "board wrist: lost: no frame for 1 s")
    assert "candump" in verdict.fix
    assert DOCTOR.exit_code(found) == 1


def test_an_unhealthy_board_fails_and_an_unknown_one_warns():
    boards = health(board("fr", "unhealthy", reason="no heartbeat"), board("fl", "unknown"))
    found = verdicts(bus("can0", ["fr", "fl"], health=boards))
    assert find(found, "board fr")[0].level == "FAIL"
    assert find(found, "board fl")[0].level == "WARN"


def test_an_unhealthy_board_is_sent_to_the_board_nodes_when_nobody_beats_it():
    quiet = "no heartbeat for more than 0.5 s, none is being sent to it"
    found = verdicts(bus("can0", ["fr"], health=health(board("fr", "unhealthy", reason=quiet))))
    [verdict] = find(found, "board fr")
    assert verdict.level == "FAIL"
    assert "actuators.launch.py" in verdict.fix
    wrong = "wrong heartbeat reply for more than 0.5 s"
    found = verdicts(bus("can0", ["fr"], health=health(board("fr", "unhealthy", reason=wrong))))
    assert "firmware" in find(found, "board fr")[0].fix


def test_a_slow_board_warns_with_its_rate():
    slow = board("fl", extra_level="warn", extra_text="sensors 20 of 50 Hz")
    found = verdicts(bus("can0", ["fl"], health=health(slow)))
    [verdict] = find(found, "board fl")
    assert verdict.level == "WARN"
    assert "sensors 20 of 50 Hz" in verdict.text


@pytest.mark.parametrize(
    ("state", "level", "fix"),
    [
        ("inactive", "WARN", "rover can start --bus can1"),
        ("unconfigured", "WARN", "rover can start --bus can1"),
        ("no answer", "FAIL", "ros2 lifecycle get /can_bus_can1"),
        ("finalized", "FAIL", "ros2 launch rover_can can.launch.py"),
    ],
)
def test_a_driver_that_is_not_active(state, level, fix):
    found = verdicts(bus("can1", ["wrist"], driver_state=state))
    [verdict] = find(found, "can1: driver")
    assert verdict.level == level
    assert fix in verdict.fix.replace("<driver>", "can_bus_can1")


def test_a_silent_manager_fails():
    found = verdicts(bus("can0", ["fr"], manager="silent", health=None))
    [verdict] = find(found, "can0: manager")
    assert (verdict.level, verdict.text) == ("FAIL", "can0: manager silent")
    assert "can_manager" in verdict.fix


def test_bus_off_and_a_disconnected_bus_fail():
    assert (
        find(verdicts(bus("can0", health=health(bus_state="bus off"))), "can0: bus")[0].level
        == "FAIL"
    )
    down = health(connected=False, bus_state="not connected")
    assert find(verdicts(bus("can0", health=down)), "can0: bus")[0].level == "FAIL"


def test_unknown_ids_on_the_bus_warn():
    found = verdicts(bus("can0", health=health(unknown_ids=12)))
    [verdict] = find(found, "can0: unknown ids")
    assert verdict.level == "WARN"
    assert "12" in verdict.text
    assert "configs/can/nodes.yaml" in verdict.fix


def test_the_interface_check_names_a_wrong_bitrate_and_the_fix():
    expected = InterfaceExpectation("can0", 500000, 4, 100)
    report = InterfaceCollector(
        expected,
        FakeRunner(
            {"ip -json -details -statistics link show can0": (0, ip_output(bitrate=250000))}
        ),
        SETUP,
        3.0,
    ).collect()
    found = verdicts(bus("can0", reports=(report,)))
    [verdict] = find(found, "can0: interface")
    assert verdict.level == "WARN"
    assert "bitrate is 250000, configs say 500000" in verdict.text
    assert SETUP in verdict.fix or SETUP in verdict.text


def test_an_error_passive_interface_names_its_bus_in_the_fix():
    expected = InterfaceExpectation("can1", 500000, 4, 100)
    runner = FakeRunner(
        {"ip -json -details -statistics link show can1": (0, ip_output(state="ERROR-PASSIVE"))}
    )
    report = InterfaceCollector(expected, runner, SETUP, 3.0).collect()
    [verdict] = find(verdicts(bus("can1", reports=(report,))), "can1: interface")
    assert (verdict.level, verdict.text) == ("WARN", "can1: interface is ERROR-PASSIVE")
    assert "--bus can1" in verdict.fix


def test_an_interface_that_is_fine_passes():
    expected = InterfaceExpectation("can0", 500000, 4, 100)
    runner = FakeRunner({"ip -json -details -statistics link show can0": (0, ip_output())})
    report = InterfaceCollector(expected, runner, SETUP, 3.0).collect()
    [verdict] = find(verdicts(bus("can0", reports=(report,))), "can0: interface")
    assert (verdict.level, verdict.text) == ("PASS", "can0: interface ERROR-ACTIVE, bitrate 500000")


def test_an_interface_that_is_not_available_is_not_checked():
    report = Report("ok", "", {"iface": "n/a (ip is not installed)"})
    [verdict] = find(verdicts(bus("can0", reports=(report,))), "can0: interface")
    assert (verdict.level, verdict.text) == (
        "WARN",
        "can0: interface not checked: ip is not installed",
    )


def test_under_voltage_fails_and_since_boot_warns():
    runner = FakeRunner({"vcgencmd get_throttled": (0, "throttled=0x1\n")})
    now = PowerCollector(runner, FakeFiles(), 80.0, 3.0).collect()
    [verdict] = find(verdicts(bus("can0"), system=now), "power")
    assert verdict.level == "FAIL"
    assert "supply" in verdict.fix
    runner = FakeRunner({"vcgencmd get_throttled": (0, "throttled=0x10000\n")})
    past = PowerCollector(runner, FakeFiles(), 80.0, 3.0).collect()
    assert find(verdicts(bus("can0"), system=past), "power")[0].level == "WARN"


def test_a_machine_without_power_data_is_not_checked():
    system = PowerCollector(FakeRunner(), FakeFiles(), 80.0, 3.0).collect()
    [verdict] = find(verdicts(bus("can0"), system=system), "power")
    assert verdict.level == "WARN"
    assert verdict.text.startswith("power not checked")


def test_without_the_supervisor_only_the_machine_is_checked():
    found = verdicts(
        bus("can0", ["fr"], driver_state="waiting", manager="off", health=None), direct=True
    )
    assert find(found, "can_supervisor is not running")[0].level == "WARN"
    assert not find(found, "board")
    assert not find(found, "can0: driver")


def test_the_lines_show_the_level_the_text_and_the_fix():
    lost = board("wrist", "lost", in_state=3.0)
    lines = DOCTOR.lines(verdicts(bus("can1", ["wrist"], health=health(lost))))
    assert any(line.startswith("FAIL board wrist: lost") and " -> " in line for line in lines)
    assert any(line.startswith("PASS can1: driver active") for line in lines)


def test_an_active_driver_the_manager_does_not_hear_fails():
    found = verdicts(bus("can0", health=health(driver_alive=False)))
    [verdict] = find(found, "can0: driver")
    assert (verdict.level, verdict.text) == ("FAIL", "can0: driver active but sends no diagnostics")
