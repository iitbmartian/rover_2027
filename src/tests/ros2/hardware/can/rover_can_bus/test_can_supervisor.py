"""can_supervisor as a real process beside fake drivers and managers. It brings the drivers up in
order and shows a lost board and an inactive driver in can/status. It forwards stop, start and
restart to the managers without undoing a stop. It brings a fallen driver back and writes a
snapshot."""

import signal
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from ament_index_python.packages import get_package_prefix
from configs_values import DRIVER_FILE, node_values
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from fake_can_stack import LATCHED, FakeCanDriver, FakeCanManager
from lifecycle_msgs.msg import Transition
from rover_configs import ConfigFiles
from rover_configs.plain_yaml import PlainYaml
from rover_msgs.msg import BoardHealth
from rover_msgs.srv import CanControl
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, wait_for
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

SUPERVISOR = ConfigFiles().path("can/supervisor.yaml")
PREFIX = Path(get_package_prefix("rover_can_bus")) / "lib" / "rover_can_bus"
TOPICS = ConfigFiles().path("can/names.yaml")
NAMES = yaml.safe_load(TOPICS.read_text())["can_supervisor"]["ros__parameters"]
GENERATED = node_values("can_supervisor")  # the buses, boards and layouts rover_configs writes
DRIVER = yaml.safe_load(DRIVER_FILE.read_text())["can_bus"]["ros__parameters"]
CONFIGURE, ACTIVATE = Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE
# faster than the shipped values, so a test waits seconds and not minutes
SETTINGS = {
    "period": 0.2,
    "status_rate": 5.0,
    "recover_after": 1.0,
    "snapshot_holdoff": 0.0,
    "collect_period": 1.0,
}


class Rig:
    """The fake buses of configs/can, a probe on can/status and the supervisor process."""

    def __init__(self, probe, drivers, managers, events, folder):
        self.probe, self.drivers, self.managers = probe, drivers, managers
        self.events, self.folder = events, folder  # events: (driver, transition), in order

    def status(self):
        """{status name without its prefix: DiagnosticStatus} of the newest can/status."""
        found = self.probe.messages("can/status", 1)
        return {s.name.split(": ", 1)[1]: s for s in found[0].status} if found else {}

    def overall(self):
        return self.status().get("overall", DiagnosticStatus())

    def wait_overall(self, test, what, timeout=20.0):
        try:
            wait_for(lambda: test(self.overall()), timeout, f"overall status: {what}")
        except AssertionError as failure:
            raise AssertionError(
                f"{failure}; it says {self.overall().message!r}; rows {sorted(self.status())}"
            ) from None

    def wait_settled(self, timeout=30.0):
        """Wait until every driver is up and every keeper is done bringing it up.

        A driver deactivated before that is taken as stopped by somebody, and left alone.
        """

        def settled():
            rows = self.status().values()
            kept = any(item.key == "keeper" for row in rows for item in row.values)
            return self.overall().level == DiagnosticStatus.OK and not kept

        try:
            wait_for(settled, timeout, "every driver up and settled")
        except AssertionError as failure:
            raise AssertionError(
                f"{failure}; it says {self.overall().message!r}; rows {sorted(self.status())}"
            ) from None

    def control(self, action, boards=(), bus=""):
        request = CanControl.Request(action=action, boards=list(boards), bus=bus)
        return self.probe.call(CanControl, NAMES["control_service"], request, timeout=20.0)


def watches():
    """One SimpleNamespace per bus with boards: bus, driver, manager, boards and the names of the
    manager's topic and services, from the parameters rover_configs writes for the supervisor."""
    found = []
    for name in GENERATED["bus_names"]:
        values = dict(GENERATED["bus"][name])
        values["boards"] = tuple(values["boards"])
        found.append(SimpleNamespace(bus=name, **values))
    return found


def command(folder, **given):
    generated = folder / "can_supervisor_generated.yaml"
    generated.write_text(
        yaml.dump({"can_supervisor": {"ros__parameters": GENERATED}}, Dumper=PlainYaml)
    )
    values = {
        "irq_priority": DRIVER["irq_priority"],
        "log_dir": folder / "snapshots",
        **SETTINGS,
        **given,
    }
    out = [str(PREFIX / "can_supervisor"), "--ros-args", "--params-file", str(TOPICS)]
    out += ["--params-file", str(SUPERVISOR), "--params-file", str(generated)]
    for name, value in values.items():
        out += ["-p", f"{name}:={value}"]
    return out


@pytest.fixture
def rig(ros, tmp_path):
    found = watches()
    events = []
    drivers = {w.bus: FakeCanDriver(w.driver, events=events) for w in found}
    healthy = {w.bus: {n: (BoardHealth.HEALTHY, 10.0) for n in w.boards} for w in found}
    managers = {w.bus: FakeCanManager(w, drivers[w.bus], healthy[w.bus]) for w in found}
    probe = Probe("supervisor_probe")
    probe.listen("can/status", DiagnosticArray, LATCHED)
    with ros.running(probe, *drivers.values(), *managers.values()):
        yield Rig(probe, drivers, managers, events, tmp_path)


@pytest.fixture
def supervisor(rig):
    with NodeProcess(command(rig.folder)) as process:
        yield process
        alive = process.alive()
        code = process.stop(signal.SIGINT, 15.0)
        print(process.output())  # shown with a failed test, complete once the process is gone
        assert alive, process.output()
        assert_clean_exit(code, process.output())


def buses(rig):
    return [name for name in rig.managers]


def active(rig):
    return all(rig.drivers[bus].state == "active" for bus in buses(rig))


@pytest.mark.limit(60)
def test_it_activates_every_driver_one_bus_after_the_other(rig, supervisor):
    wait_for(lambda: active(rig), 30.0, "every driver active")
    first, second = (rig.drivers[bus].get_name() for bus in buses(rig))
    assert rig.events == [
        (first, CONFIGURE),
        (first, ACTIVATE),
        (second, CONFIGURE),
        (second, ACTIVATE),
    ]
    rig.wait_overall(lambda s: s.level == DiagnosticStatus.OK, "ok")
    assert rig.overall().message.startswith(f"{len(buses(rig))} buses and ")


@pytest.mark.limit(60)
def test_a_lost_board_and_an_inactive_driver_show_in_the_status(rig, supervisor):
    rig.wait_settled()
    second = buses(rig)[1]
    board = next(iter(rig.managers[second].boards))
    rig.managers[second].boards[board] = (BoardHealth.LOST, 3.0)
    rig.drivers[second].state = "inactive"  # somebody deactivated it: nobody undoes that
    # the keeper names why it leaves the driver alone: "(left inactive)" after the phrase
    rig.wait_overall(
        lambda s: (
            s.message.startswith(f"{second}: driver inactive (left inactive); ")
            and f"board {board} lost for " in s.message
        ),
        "inactive driver and lost board",
    )
    assert rig.overall().level == DiagnosticStatus.ERROR
    assert rig.status()[f"board {board}"].level == DiagnosticStatus.ERROR
    assert rig.status()[f"bus {second}"].level == DiagnosticStatus.WARN
    time.sleep(3.0)
    assert rig.drivers[second].state == "inactive"


@pytest.mark.limit(90)
def test_stop_start_and_restart_reach_the_manager_of_the_bus(rig, supervisor):
    wait_for(lambda: active(rig), 30.0, "every driver active")
    first, second = buses(rig)

    stopped = rig.control("stop", bus=second)
    assert stopped.success, stopped.message
    assert stopped.message == f"{second}: stop done"
    assert rig.managers[second].commands == [("stop", ())]
    assert rig.managers[first].commands == []
    time.sleep(3.0)  # longer than recover_after: a stop stays a stop
    assert rig.drivers[second].state == "inactive"
    rig.wait_overall(
        lambda s: f"{second}: driver inactive (stopped by command)" in s.message, "stop"
    )

    started = rig.control("start", bus=second)
    assert started.success, started.message
    wait_for(lambda: rig.drivers[second].state == "active", 10.0, "driver active again")

    restarted = rig.control("restart")
    assert restarted.success, restarted.message
    assert [line.split(":")[0] for line in restarted.message.splitlines()] == [first, second]
    assert all(("restart", ()) in m.commands for m in rig.managers.values())


@pytest.mark.limit(60)
def test_boards_go_to_their_manager_and_a_bad_request_is_refused(rig, supervisor):
    wait_for(lambda: active(rig), 30.0, "every driver active")
    first, second = buses(rig)
    own = next(iter(rig.managers[first].boards))
    other = next(iter(rig.managers[second].boards))
    answer = rig.control("stop", [own, other])
    assert answer.success, answer.message
    assert rig.managers[first].commands == [("stop", (own,))]
    assert rig.managers[second].commands == [("stop", (other,))]
    assert all(d.state == "active" for d in (rig.drivers[first], rig.drivers[second]))

    refused = rig.control("stop", ["nobody"])
    assert not refused.success
    assert refused.message.startswith("unknown board nobody")
    assert rig.control("pause").message.startswith("action must be")


@pytest.mark.limit(60)
def test_a_failing_manager_gives_a_failed_answer_with_its_reason(rig, supervisor):
    wait_for(lambda: active(rig), 30.0, "every driver active")
    first, second = buses(rig)
    rig.managers[second].fail = True
    answer = rig.control("restart")
    assert not answer.success
    assert answer.message.splitlines() == [f"{first}: restart done", f"{second}: restart failed"]


@pytest.mark.limit(60)
def test_status_through_the_service_lists_every_row(rig, supervisor):
    wait_for(lambda: active(rig), 30.0, "every driver active")
    rig.wait_overall(lambda s: s.level == DiagnosticStatus.OK, "ok")
    answer = rig.control("status")
    assert answer.success
    assert answer.message.splitlines()[-1].startswith("ok     overall:")
    assert any(
        line.split(":")[0].endswith("bus " + buses(rig)[0]) for line in answer.message.splitlines()
    )


@pytest.mark.limit(60)
def test_a_driver_that_fell_to_unconfigured_is_brought_back(rig, supervisor):
    wait_for(lambda: active(rig), 30.0, "every driver active")
    first = buses(rig)[0]
    before = len(rig.drivers[first].steps)
    rig.drivers[first].state = "unconfigured"  # its process restarted, say
    wait_for(lambda: rig.drivers[first].state == "active", 15.0, "the driver back")
    assert rig.drivers[first].steps[before:] == [CONFIGURE, ACTIVATE]


@pytest.mark.limit(60)
def test_a_lost_board_makes_a_snapshot_the_status_names(rig, ros, supervisor):
    rig.wait_settled()
    first = buses(rig)[0]
    board = next(iter(rig.managers[first].boards))
    assert "snapshot " not in rig.overall().message, "the bring-up took a snapshot"
    rig.managers[first].boards[board] = (BoardHealth.LOST, 2.0)

    def names_the_lost_board(overall):
        if "snapshot " not in overall.message:
            return False
        report = Path(overall.message.rsplit("snapshot ", 1)[1]) / "report.txt"
        return report.is_file() and report.read_text().startswith(f"reason: board {board} lost")

    rig.wait_overall(names_the_lost_board, f"a snapshot of board {board} lost")
    folder = Path(rig.overall().message.rsplit("snapshot ", 1)[1])
    assert (folder / "frames.jsonl").is_file()
    again = rig.probe.call(Trigger, NAMES["snapshot_service"], Trigger.Request(), timeout=10.0)
    assert again.success and Path(again.message).is_dir()
