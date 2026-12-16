"""can_manager as a real process, with fake boards on vcan0 and a fake can_bus. The boards get node
ids that nothing else in the repository uses, so other traffic on vcan0 does not disturb them."""

import csv
import os
import subprocess
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from can_boards import CHANNEL, NO_CHANNEL, Boards, can_id, require_bus
from configs_values import DRIVER, DRIVER_FILE, MANAGER, MANAGER_FILE, NAMES_FILE, full, node_args
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.srv import ListParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHealth, CanHealth
from rover_msgs.srv import CanBoards, CanControl
from rover_test_utils import (
    NamePattern,
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    load_contract,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_can_bus"))
CONFIG = full(MANAGER_FILE)
PREFIX = Path(get_package_prefix("rover_can_bus")) / "lib" / "rover_can_bus"
NODES = {"fr": 41, "wrist": 45, "elbow": 47}
STRANGER = 43  # a node that is no board
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def argv(config=CONFIG, **params):
    out = [str(PREFIX / "can_manager"), "--ros-args", *node_args(MANAGER)]
    out += ["--params-file", str(config)]
    for name, value in params.items():
        out += ["-p", f"{name.replace('__', '.')}:={value}"]
    return out


def manager_argv(folder, channel=CHANNEL, **params):
    values = {
        "channel": channel,
        "devices": "[" + ",".join(NODES) + "]",
        "log_dir": str(folder),
        **{f"device__{name}__node_id": node for name, node in NODES.items()},
        **params,
    }
    return argv(**values)


class FakeBoards:
    """The three boards, and the heartbeats the host sends to the wheel and wrist, every 50 ms."""

    def __init__(self, bus):
        self.bus = bus
        self.silent = set()  # boards that send nothing
        self.no_reply = False
        self.wrong_reply = False
        self.sent = []  # ids of every frame put on the bus
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def send(self, ident, data):
        self.sent.append(ident)
        self.bus.send(ident, data)

    def _run(self):
        count = 0
        while not self._stop.wait(0.05):
            count = (count + 1) % 100
            a, b = count, 200
            self.send(can_id(NODES["fr"], 2), bytes([a, b]))  # the host's
            if "fr" not in self.silent:
                self.send(can_id(NODES["fr"], 4), bytes(8))  # sensors of the wheel class
                if not self.no_reply:
                    total = a + b + (1 if self.wrong_reply else 0)
                    # heartbeat_reply of the wheel class: 8 bytes, the sum first, the rest zero
                    self.send(can_id(NODES["fr"], 6), total.to_bytes(2, "little") + bytes(6))
            self.send(can_id(NODES["wrist"], 0), bytes([a, b]))  # the host's
            if "wrist" not in self.silent:
                self.send(can_id(NODES["wrist"], 2), bytes(8))
                self.send(can_id(NODES["wrist"], 1), (a + b).to_bytes(2, "little"))
            if "elbow" not in self.silent:
                self.send(can_id(NODES["elbow"], 1), bytes(8))

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)


class FakeDriver:
    """What can_manager uses of can_bus: lifecycle, the board gate and diagnostics."""

    def __init__(self, probe):
        self.state = State.PRIMARY_STATE_ACTIVE
        self.stopped = set()
        self.calls = []
        probe.create_service(GetState, "can_bus_can0/get_state", self.get_state)
        probe.create_service(ChangeState, "can_bus_can0/change_state", self.change_state)
        probe.create_service(CanBoards, "can_bus_can0/set_boards", self.set_boards)
        self.pub = probe.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.clock = probe.get_clock()
        probe.create_timer(0.1, self.report)

    def get_state(self, request, response):
        response.current_state.id = self.state
        return response

    def change_state(self, request, response):
        active = request.transition.id == Transition.TRANSITION_ACTIVATE
        self.calls.append("activate" if active else "deactivate")
        self.state = State.PRIMARY_STATE_ACTIVE if active else State.PRIMARY_STATE_INACTIVE
        response.success = True
        return response

    def set_boards(self, request, response):
        self.calls.append(("enable " if request.enable else "disable ") + ",".join(request.boards))
        if request.enable:
            self.stopped -= set(request.boards)
        else:
            self.stopped |= set(request.boards)
        response.success = True
        response.message = "done"
        return response

    def report(self):
        active = self.state == State.PRIMARY_STATE_ACTIVE
        values = {"stopped": ",".join(sorted(self.stopped))}
        if active:
            values.update(
                {"link.connected": "true", "link.bus_off": "false", "tx.send_failed": "7"}
            )
        driver = DiagnosticStatus(
            name=f"can_bus_can0: {CHANNEL}",
            level=DiagnosticStatus.OK if active else DiagnosticStatus.WARN,
            message="ok" if active else "inactive",
            values=[KeyValue(key=k, value=v) for k, v in values.items()],
        )
        sensor = DiagnosticStatus(name="fr_sensor: fr", hardware_id="fr", message="ok")
        actuator = DiagnosticStatus(
            name="fr_actuator: fr",
            hardware_id="fr",
            level=DiagnosticStatus.WARN,
            message="refusing drive commands",
        )
        array = DiagnosticArray(status=[driver, sensor, actuator])
        array.header.stamp = self.clock.now().to_msg()
        self.pub.publish(array)


class Manager:
    def __init__(self, probe, process):
        self.probe = probe
        self.process = process
        probe.listen("can/can0/health", CanHealth, LATCHED)
        self.control = probe.create_client(CanControl, "can/can0/control")

    def health(self):
        assert self.process.alive(), f"the manager exited\n{self.process.output()}"
        messages = self.probe.messages("can/can0/health", 1)
        return messages[0] if messages else None

    def board(self, name):
        health = self.health()
        return next((b for b in health.boards if b.name == name), None) if health else None

    def wait_state(self, name, state, timeout=8.0):
        def reached():
            board = self.board(name)
            return board if board and board.state == state else None

        def what():
            board = self.board(name)
            return f"{name} in state {state}, it is {board and (board.state, board.reason)}"

        try:
            return wait_for(reached, timeout, what())
        except AssertionError:
            raise AssertionError(what()) from None

    def call(self, client, request):
        assert client.wait_for_service(timeout_sec=10.0), client.srv_name
        future = client.call_async(request)
        wait_for(future.done, 10.0, client.srv_name)
        return future.result()

    def command(self, action, boards=()):
        return self.call(self.control, CanControl.Request(action=action, boards=list(boards)))


@contextmanager
def running(ros, command, probe=None, env=None):
    probe = probe or Probe()
    with ros.running(probe), NodeProcess(command, env) as process:
        manager = Manager(probe, process)
        wait_for(manager.health, 15.0, "can/can0/health")
        yield manager
        assert_clean_exit(process.stop(), process.output())


@pytest.fixture
def bus():
    require_bus()
    observer = Boards()
    yield observer
    observer.close()


@pytest.fixture
def fakes(bus):
    boards = FakeBoards(bus)
    yield boards
    boards.close()


def rows(folder):
    out = []
    for path in sorted(Path(folder).glob("can_manager*.csv"), reverse=True):
        with open(path, newline="") as f:
            out += list(csv.DictReader(f))
    return out


@pytest.mark.limit(60)
def test_boards_stop_and_return(ros, bus, fakes, tmp_path):
    names = ("fr", "wrist", "elbow")
    with running(ros, manager_argv(tmp_path)) as manager:
        for name in names:
            manager.wait_state(name, BoardHealth.HEALTHY)

        fakes.no_reply = True  # frames go on, the heartbeat is gone
        board = manager.wait_state("fr", BoardHealth.UNHEALTHY)
        assert "no heartbeat" in board.reason
        fakes.no_reply = False
        manager.wait_state("fr", BoardHealth.HEALTHY)

        fakes.wrong_reply = True
        wait_for(lambda: "wrong heartbeat" in manager.board("fr").reason, 8.0, "a wrong heartbeat")
        assert manager.board("fr").state == BoardHealth.UNHEALTHY
        fakes.wrong_reply = False
        manager.wait_state("fr", BoardHealth.HEALTHY)

        fakes.silent = {"fr", "wrist", "elbow"}
        for name in names:
            manager.wait_state(name, BoardHealth.LOST)
        fakes.silent = set()
        for name in names:
            manager.wait_state(name, BoardHealth.HEALTHY)

        fakes.send(can_id(STRANGER, 3), b"\x01")
        fakes.send(can_id(NODES["elbow"], 1), b"\x01")  # too short
        wait_for(
            lambda: (
                can_id(STRANGER, 3) in manager.health().unknown_can_ids
                and manager.board("elbow").wrong_lengths >= 1
            ),
            5.0,
            "the bad frames to be counted",
        )
        health = manager.health()
        assert health.connected and health.bus_state == "ok" and health.bus_load > 0
        # a whole rate window after the silence
        wait_for(lambda: manager.board("fr").rx_rate > 10, 5.0, "the rate of fr")
        fr = manager.board("fr")
        assert fr.rx_frames > 20 and fr.tx_frames > 10
        assert 0 <= fr.heartbeat_delay < 0.1 and fr.wrong_heartbeats > 0
        types = {t.name: t for t in fr.types}
        assert types["sensors"].frames > 10 and types["heartbeat"].sent
        assert types["sensors"].longest_gap > 0.5  # the silence above

        reset = manager.probe.create_client(Trigger, "can/can0/health/reset")
        assert manager.call(reset, Trigger.Request()).success
        wait_for(lambda: manager.board("fr").wrong_heartbeats == 0, 3.0, "counters reset")
        assert manager.board("fr").state == BoardHealth.HEALTHY

        status = manager.command("status", ["fr"])
        assert status.success and "healthy" in status.message and "elbow" not in status.message
        cli = subprocess.run(
            [str(PREFIX / "can_control"), "status"], capture_output=True, text=True, timeout=30
        )
        assert cli.returncode == 0, cli.stderr
        assert "wrist" in cli.stdout and "load" in cli.stdout

        # The fakes send on the socket that listens, which does not hear itself: whatever it saw
        # for these boards came from somebody else, and only the manager knows these ids.
        assert [i for _, i, _ in bus.rows if i >> 5 in (*NODES.values(), STRANGER)] == []

    log = rows(tmp_path)
    assert {r["event"] for r in log} == {"health", "command", "counts"}
    changes = [r["state"] for r in log if r["event"] == "health" and r["board"] == "fr"]
    assert {"healthy", "unhealthy", "lost"} <= set(changes)
    assert any(r["board"] == "fr" and int(r["rx_frames"] or 0) > 0 for r in log)


@pytest.mark.limit(60)
def test_a_silent_or_wrong_board_is_an_error_in_diagnostics(ros, bus, fakes, tmp_path):
    probe = Probe()
    probe.listen("diagnostics", DiagnosticArray, 100)

    def status(name):
        for message in reversed(probe.messages("diagnostics")):
            for item in message.status:
                if item.name == f"can_manager_can0: {name}":
                    return item.level, item.message
        return None, ""

    def wait_level(name, level, text):
        wait_for(
            lambda: status(name)[0] == level and text in status(name)[1],
            10.0,
            f"{name} {text}",
        )

    with running(ros, manager_argv(tmp_path), probe):
        wait_level("fr", DiagnosticStatus.OK, "healthy")
        fakes.no_reply = True  # frames go on: unhealthy
        wait_level("fr", DiagnosticStatus.ERROR, "unhealthy: no heartbeat")
        fakes.no_reply = False
        wait_level("fr", DiagnosticStatus.OK, "healthy")
        fakes.wrong_reply = True
        wait_level("fr", DiagnosticStatus.ERROR, "unhealthy: wrong heartbeat reply")
        fakes.wrong_reply = False
        fakes.silent = {"fr"}  # nothing at all: lost
        wait_level("fr", DiagnosticStatus.ERROR, "lost")
        assert status("wrist")[0] == DiagnosticStatus.OK


def wait_for_quiet(bus, quiet=1.0, timeout=60.0):
    wait_for(
        lambda: not bus.rows or time.monotonic() - bus.rows[-1][0] > quiet,
        timeout,
        f"{CHANNEL} to be quiet",
    )


@pytest.mark.limit(110)
def test_it_never_sends(ros, bus, tmp_path):
    """Nothing at all on the bus while the manager starts, judges and is commanded. Another test
    may use vcan0 at the same time, so a quiet run is looked for."""
    seen = []
    for attempt in range(4):
        wait_for_quiet(bus, timeout=20.0)
        since = time.monotonic()
        with running(
            ros, manager_argv(tmp_path / str(attempt)), Probe(f"probe{attempt}")
        ) as manager:
            manager.wait_state("fr", BoardHealth.LOST)
            for action in ("status", "stop", "start", "restart"):
                manager.command(action, ["fr"])
                manager.command(action)
        seen = [i for t, i, _ in list(bus.rows) if t >= since]
        if not seen:
            return
    raise AssertionError(f"frames on {CHANNEL} while only the manager ran: {sorted(set(seen))}")


@pytest.mark.limit(40)
def test_it_runs_without_a_bus_and_without_a_driver(ros, tmp_path):
    with running(ros, manager_argv(tmp_path, channel=NO_CHANNEL)) as manager:
        manager.wait_state("fr", BoardHealth.LOST)
        health = manager.health()
        assert not health.connected and health.bus_state == "not connected"
        assert not health.driver_alive
        for boards in ([], ["fr"]):
            answer = manager.command("stop", boards)
            assert not answer.success, answer.message
        assert "no such board" in manager.command("stop", ["nothing"]).message


@pytest.mark.limit(60)
def test_start_stop_and_restart_go_to_the_driver(ros, tmp_path):
    probe = Probe()
    driver = FakeDriver(probe)
    with running(ros, manager_argv(tmp_path, channel=NO_CHANNEL), probe) as manager:
        wait_for(lambda: manager.health().driver_alive, 10.0, "the driver to be seen")
        said = "fr_actuator: fr: refusing drive commands; fr_sensor: fr: ok"  # worst first
        wait_for(lambda: manager.board("fr").decoder == said, 5.0, "both nodes of fr")
        assert manager.health().driver_send_failed == 7

        answer = manager.command("stop", ["fr", "elbow"])
        assert answer.success, answer.message
        assert driver.calls == ["disable fr,elbow"]
        manager.wait_state("fr", BoardHealth.STOPPED)
        assert manager.board("wrist").state != BoardHealth.STOPPED

        driver.calls.clear()
        driver.stopped = set()  # restarted: its gate is open again
        wait_for(lambda: driver.stopped == {"fr", "elbow"}, 10.0, "the choice applied again")
        assert driver.calls[0] == "disable elbow,fr"

        driver.calls.clear()
        assert manager.command("restart", ["fr"]).success
        assert driver.calls == ["disable fr", "enable fr"]
        wait_for(lambda: manager.board("fr").state != BoardHealth.STOPPED, 5.0, "fr started")
        assert manager.board("elbow").state == BoardHealth.STOPPED

        driver.calls.clear()
        assert manager.command("stop").success
        assert driver.calls == ["deactivate"]
        for name in NODES:
            manager.wait_state(name, BoardHealth.STOPPED)
        assert manager.command("start").success
        assert manager.command("restart").success
        assert driver.calls == ["deactivate", "activate", "deactivate", "activate"]
        wait_for(lambda: manager.board("wrist").state != BoardHealth.STOPPED, 5.0, "started")

    commands = [r["detail"] for r in rows(tmp_path) if r["event"] == "command"]
    assert "stop fr,elbow" in commands
    assert any("applied again" in c for c in commands)


@pytest.mark.limit(60)
def test_the_whole_stack_of_the_real_driver(ros, tmp_path):
    """The real can_bus, on an interface that does not exist, so nothing goes on a bus."""
    driver = [str(PREFIX / "can_bus"), "--ros-args", *node_args(DRIVER), "--params-file"]
    driver += [str(full(DRIVER_FILE)), "-p", f"channel:={NO_CHANNEL}"]
    with NodeProcess(driver) as can_bus:
        with running(ros, manager_argv(tmp_path, channel=NO_CHANNEL)) as manager:
            wait_for(lambda: manager.health().driver_status == "not connected", 15.0, "can_bus")
            for action, status in (("stop", "inactive"), ("start", "not connected")):
                answer = manager.command(action)
                assert answer.success, answer.message
                wait_for(lambda s=status: manager.health().driver_status == s, 5.0, status)
                stopped = [b.state == BoardHealth.STOPPED for b in manager.health().boards]
                assert all(stopped) if action == "stop" else not any(stopped)
            assert manager.command("restart").success
        assert_clean_exit(can_bus.stop(), can_bus.output())


@pytest.mark.limit(40)
def test_the_log_rotates(ros, tmp_path):
    command = manager_argv(
        tmp_path, channel=NO_CHANNEL, rate_period=0.05, log_max_bytes=2048, log_files=3
    )
    with running(ros, command):
        wait_for(lambda: len(list(tmp_path.glob("*.csv"))) == 3, 10.0, "three log files")
        settle(1.0)
    files = sorted(p.name for p in tmp_path.iterdir())
    assert files == ["can_manager.1.csv", "can_manager.2.csv", "can_manager.csv"]
    for name in files:
        text = (tmp_path / name).read_text()
        assert len(text) <= 2048 and text.startswith("time,event,board,state,"), name


class Declared:
    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


def declared_names(manager):
    client = manager.probe.create_client(ListParameters, "can_manager_can0/list_parameters")
    return manager.call(client, ListParameters.Request()).result.names


@pytest.mark.limit(40)
def test_the_graph_and_the_file_match(ros, tmp_path):
    with running(ros, argv(channel=NO_CHANNEL, log_dir=tmp_path)) as manager:
        contract = load_contract(SHARE / "contract.yaml", by="manager")
        # the probe listens to the health topic, so it does not disturb the check of the manager
        assert contract_problems(manager.probe, contract, ["can_manager_can0"]) == []
        services = dict(manager.probe.get_service_names_and_types())
        for entry in contract["services"]:
            pattern = NamePattern(entry["name"])
            found = [t for name, t in services.items() if pattern.matches(name.lstrip("/"))]
            assert found and all(t == [entry["type"]] for t in found), entry["name"]
        # the "/**" block of names.yaml holds the rx and tx topic names of the board nodes
        shared = yaml_parameters(NAMES_FILE, "/**")
        params = {
            k: v for k, v in yaml_parameters(CONFIG, "can_manager_can0").items() if k not in shared
        }
        assert unknown_parameters(Declared(declared_names(manager)), params) == []


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    ("name", "file"),
    [("poll_period", "manager.yaml"), ("health_topic", "names.yaml"), ("channel", "buses.yaml")],
)
def test_a_node_without_a_parameter_stops_and_names_it_and_its_file(name, file, tmp_path):
    tree = yaml.safe_load(CONFIG.read_text())
    for block in tree.values():
        block["ros__parameters"].pop(name, None)
    only = tmp_path / "without.yaml"
    only.write_text(yaml.safe_dump(tree))
    env = {**os.environ, "HOME": str(tmp_path)}
    done = subprocess.run(argv(only), capture_output=True, text=True, timeout=30, env=env)
    assert done.returncode != 0
    assert f"parameter {name} is not set; it belongs in configs/can/{file}" in (
        done.stdout + done.stderr
    )
