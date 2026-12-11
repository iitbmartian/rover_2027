"""The real can_manager beside the real driver and its gate, through can.launch.py on vcan0
with fake boards: health, start, stop and restart by rover can, the log, and a driver that dies.

The fake boards' socket does not hear its own frames, so every frame it records was sent by the
host: the driver, as the manager never sends."""

import csv
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
from can_system import CanSystem
from diagnostic_msgs.msg import DiagnosticArray
from firmware_boards import BASE, GRIPPER, WHEELS, WRIST, FirmwareBoards, can_id, release_brake
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import (
    BaseCommand,
    BaseReadings,
    BoardHealth,
    CanFrame,
    CanHealth,
    GripperReadings,
    WheelBoardState,
    WristCommand,
    WristReadings,
)
from rover_test_utils import Probe, wait_for
from sensor_msgs.msg import JointState
from wheel_common import MOTORS, duty
from wheel_common import command as drive_command

# firmware_boards put the folder of the driver's tests on the path
from can_boards import SAFE_AT_START, require_bus  # isort: skip

pytestmark = pytest.mark.ros

REPO = Path(__file__).resolve().parents[5]
ODRIVES = (6, 7)
HEALTH = ("can/health", "can/can1/health")  # the managers of the drive bus and of the payload bus
WHEEL_BOARDS = ("fr", "fl", "br", "bl")
BOARDS = (*WHEEL_BOARDS, "wrist", "shoulder", "elbow", "base", "gripper")
NODE = dict(zip(BOARDS, (1, 2, 3, 4, WRIST, 6, 7, BASE, GRIPPER), strict=True))
LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
# a decoder topic of boards whose telemetry is steady enough to count
OUTPUTS = {
    "wheels": "hw/drive/fl/wheel_state",  # a wheel no test here stops
    "wrist": "wrist_readings",
    "base": "base_readings",
    "gripper": "gripper_readings",
}


class Rover(FirmwareBoards):
    """The firmware boards and two ODrives. mute: nodes that stream but answer no heartbeat."""

    def __init__(self):
        self.mute = set()
        super().__init__()

    def _answer(self, ident, data):
        node, kind = ident >> 5, ident & 31
        beat = 2 if node in WHEELS else 0
        if node in self.mute and kind == beat:
            return
        super()._answer(ident, data)

    def _readings(self, board):
        super()._readings(board)
        if board == "wrist":  # every 0.2 s: the ODrives' heartbeat, idle and without an error
            for node in ODRIVES:
                self._put(node, 1, bytes(8))

    def sent_to(self, name, since, until=None):
        """(type, data) of the frames the host sent to a board."""
        return [
            (i & 31, d)
            for t, i, d in list(self.rows)
            if i >> 5 == NODE[name] and t >= since and (until is None or t < until)
        ]


@pytest.fixture
def rover_boards():
    require_bus()
    fake = Rover()
    yield fake
    fake.close()


class Watch:
    def __init__(self, probe):
        self.probe = probe
        self.explain = None  # what a failed wait adds to its message, set once the system runs
        for topic in HEALTH:
            probe.listen(topic, CanHealth, LATCHED)
        for name in BOARDS:  # what the board nodes publish for the driver to send
            probe.listen(f"can/{name}/tx", CanFrame, 1000)
        for name, topic in OUTPUTS.items():
            kind = {
                "wrist": WristReadings,
                "base": BaseReadings,
                "gripper": GripperReadings,
            }.get(name, WheelBoardState)
            probe.listen(topic, kind, 2000)
        probe.listen("hw/drive/fr/wheel_state", WheelBoardState, 2000)
        drives = {
            w: probe.create_publisher(JointState, f"hw/drive/{w}/duty", 10) for w in WHEEL_BOARDS
        }
        wrist = probe.create_publisher(WristCommand, "wrist_commands", 10)
        base = probe.create_publisher(BaseCommand, "base_commands", 10)

        def commands():  # something that is not safe, all the time
            for w, drive in drives.items():
                drive.publish(duty(drive_command(), w))
            wrist.publish(WristCommand(vel_l=0.5, vel_r=0.5))
            base.publish(BaseCommand(velocity=0.5, velocity_2=0.5))

        probe.create_timer(0.05, commands)
        release_brake(probe)  # the released state, as the brake node publishes it
        probe.listen("diagnostics", DiagnosticArray, 100)

    def counted(self, wheel):
        """Commands the actuator node of a wheel counted."""
        for message in reversed(self.probe.messages("diagnostics")):
            for status in message.status:
                if status.name == f"{wheel}_actuator: {wheel}":
                    return int({v.key: v.value for v in status.values}["refused"])
        return 0

    def boards(self):
        found = {}
        for topic in HEALTH:
            messages = self.probe.messages(topic, 1)
            found |= {b.name: b for b in messages[0].boards} if messages else {}
        return found

    def wait_states(self, wanted, timeout=15.0):
        def reached():
            boards = self.boards()
            return all(n in boards and boards[n].state == s for n, s in wanted.items())

        try:
            wait_for(reached, timeout, "health")
        except AssertionError:
            found = {n: (b.state, b.reason) for n, b in self.boards().items()}
            more = f"\n{self.explain()}" if self.explain else ""
            raise AssertionError(f"wanted {wanted}, health is {found}{more}") from None

    def healthy(self, names=BOARDS, timeout=20.0):
        self.wait_states(dict.fromkeys(names, BoardHealth.HEALTHY), timeout)


def cli(*args, ok=True):
    out = subprocess.run(
        [str(REPO / "tools" / "rover"), "can", *args], capture_output=True, text=True, timeout=60
    )
    assert (out.returncode == 0) == ok, f"{args}: {out.returncode}\n{out.stdout}\n{out.stderr}"
    return out.stdout + out.stderr


def cli_text(*args):
    """What `rover can` printed, whatever its exit code, and never an error of its own."""
    try:
        out = subprocess.run(
            [str(REPO / "tools" / "rover"), "can", *args],
            capture_output=True,
            text=True,
            timeout=30,
        )
    except subprocess.TimeoutExpired:
        return f"rover can {' '.join(args)}: no answer in 30 s"
    return out.stdout + out.stderr


def rates(watch, boards, window=2.0):
    """Over a window: messages of each decoder's topic, and heartbeats sent to each board."""
    before = {n: watch.probe.count(t) for n, t in OUTPUTS.items()}
    since = time.monotonic()
    time.sleep(window)
    out = {n: watch.probe.count(t) - before[n] for n, t in OUTPUTS.items()}
    beats = {}
    for name in BOARDS:
        beat = 2 if NODE[name] in WHEELS else 0
        if name not in ("shoulder", "elbow"):
            frames = boards.sent_to(name, since, since + window)
            beats[name] = sum(kind == beat for kind, _ in frames)
    return out, beats


def heartbeat_path(watch, boards, window=1.0):
    """Over the last window: the frames each board node published on can/<board>/tx, and the
    heartbeats the driver put on the bus. Published heartbeats missing on the bus were lost between
    node and driver; a gripper node publishes heartbeats only while gripper_readings arrive."""
    since = time.monotonic() - window
    rows = []
    for name in BOARDS:
        if name in ("shoulder", "elbow"):
            continue  # an ODrive sends its own heartbeat
        beat = 2 if NODE[name] in WHEELS else 0
        published = [m.type for t, m in watch.probe.rx[f"can/{name}/tx"] if t >= since]
        on_bus = sum(kind == beat for kind, _ in boards.sent_to(name, since))
        rows.append(
            f"{name}: {published.count(beat)} heartbeats published of {len(published)} frames "
            f"(types {sorted(set(published))}), {on_bus} on the bus"
        )
    readings = sum(t >= since for t, _ in watch.probe.rx[OUTPUTS["gripper"]])
    rows.append(f"gripper_readings: {readings}")
    return f"in the last {window} s:\n" + "\n".join(rows)


def assert_unchanged(base, now, except_for):
    """Every rate, but those of the boards in except_for, is within 20% (and 2) of what it was.

    The wheels topic carries all four wheels in one count, so stopping a wheel takes its quarter
    off that count: what is compared is what the wheels still running gave before.
    """
    running = [w for w in WHEEL_BOARDS if w not in except_for]
    for kind, (was, is_now) in enumerate(zip(base, now, strict=True)):
        for name, count in was.items():
            if name in except_for:
                continue
            wanted = count * len(running) / len(WHEEL_BOARDS) if name == "wheels" else count
            assert is_now[name] >= 0.8 * wanted - 2, (kind, name, wanted, is_now[name])


def safe_ids(name):
    return {i: d for i, d in SAFE_AT_START.items() if i >> 5 == NODE[name]}


def check_stopped(watch, boards, names, since):
    """The safe frames went out, then nothing is sent, and nothing is published from them."""
    time.sleep(0.5)
    quiet = time.monotonic()
    counts = {n: watch.probe.count(OUTPUTS[n]) for n in names if n in OUTPUTS}
    time.sleep(1.0)
    for name in names:
        assert boards.sent_to(name, quiet) == [], name
        for ident, data in safe_ids(name).items():
            frames = [d for _, d in boards.frames(ident, since)]
            assert frames and frames[-1] == data, (name, hex(ident), frames[-3:])
            # a command that was running is followed by the one safe frame of the stop (a silent one
            # has its safe frame again every command_timeout, until the stop)
            tail = frames[max((i for i, d in enumerate(frames) if d != data), default=-1) + 1 :]
            if any(d != data for d in frames):
                assert len(tail) == 1, (name, hex(ident), tail)
    for name, count in counts.items():
        assert watch.probe.count(OUTPUTS[name]) == count, name


def log_rows(folder):
    """Rows of every manager's log: the first bus's in folder, each other bus's in a subfolder named
    after the bus (rover_configs LaunchFiles.manager), rotated files included."""
    out = []
    for path in sorted(Path(folder).rglob("can_manager*.csv"), reverse=True):
        with open(path, newline="") as f:
            out += list(csv.DictReader(f))
    return out


def container_of(launch):
    out = subprocess.run(
        ["pgrep", "-g", str(launch.proc.pid), "-f", "component_container"],
        capture_output=True,
        text=True,
    )
    return [int(p) for p in out.stdout.split()]


def status_rows(text):
    """{row name: line} of what `rover can status` printed, such as 'board fr' or 'bus can0'.

    A line is the level, the row name and its message: 'ok     board fr: healthy: heartbeat ok'.
    """
    found = {}
    for line in text.splitlines():
        words = line.split(maxsplit=1)
        if len(words) == 2 and words[0] in ("ok", "warn", "error"):
            found[words[1].split(": ", 1)[0]] = line
    return found


def check_status():
    # the supervisor answers: a row per bus (named as in configs/can/buses.yaml, not by its
    # interface), a row per board, the machine and the overall row last
    rows = status_rows(cli("status"))
    wanted = ["bus can0", "bus can1", *(f"board {n}" for n in BOARDS), "overall"]
    assert [n for n in wanted if n not in rows] == [], rows
    assert all(rows[n].startswith("ok ") for n in wanted), rows
    assert rows["overall"].endswith(f"2 buses and {len(BOARDS)} boards ok"), rows["overall"]
    # named boards go to the managers of their buses (rover can asks the supervisor only for the
    # whole system), which answer a line per board: its name first, then its health
    text = cli("status", "fr", "wrist")
    assert "\nfr " in text and "\nwrist " in text and "\nelbow " not in text, text
    assert not status_rows(text), text
    assert "unknown board" in cli("stop", "nothing", ok=False)


def check_one_board(watch, boards, before):
    probe = watch.probe
    since = time.monotonic()
    cli("stop", "fr")
    watch.wait_states({"fr": BoardHealth.STOPPED})
    check_stopped(watch, boards, ["fr"], since)
    assert_unchanged(before, rates(watch, boards), ["fr"])
    watch.healthy([n for n in BOARDS if n != "fr"], 1.0)
    since = time.monotonic()
    cli("start", "fr")
    watch.healthy()

    def fr():
        return len(probe.messages("hw/drive/fr/wheel_state"))

    count = fr()
    wait_for(lambda: fr() > count, 5.0, "fr published again")
    since = time.monotonic()
    cli("restart", "fr")
    watch.healthy()
    # safe on the way down; on the way up a command may be quicker than the safe frame
    for ident, data in safe_ids("fr").items():
        assert data in [d for _, d in boards.frames(ident, since)], hex(ident)


def check_several_boards(watch, boards, before):
    several = ["wrist", "base", "gripper", "elbow"]
    since = time.monotonic()
    cli("stop", *several)
    watch.wait_states(dict.fromkeys(several, BoardHealth.STOPPED))
    check_stopped(watch, boards, several, since)
    assert_unchanged(before, rates(watch, boards), several)
    cli("start", *several)
    watch.healthy()
    cli("restart", "wrist,base")
    watch.healthy()
    assert_unchanged(before, rates(watch, boards), [])


def check_missing_heartbeat(watch, boards):
    # a missing heartbeat while frames go on, and its return
    quiet = {"fl": 2, "wrist": WRIST, "base": BASE, "gripper": GRIPPER}
    boards.mute = set(quiet.values())
    watch.wait_states(dict.fromkeys(quiet, BoardHealth.UNHEALTHY))
    assert all("heartbeat" in watch.boards()[n].reason for n in quiet)
    watch.healthy(["fr", "br", "bl", "shoulder", "elbow"], 1.0)
    # the wheel actuator sends no duty to the wheel without a heartbeat reply and counts what it
    # holds back, from can/health; the other wheels go on
    before = {w: watch.counted(w) for w in ("fl", "fr")}
    wait_for(lambda: watch.counted("fl") > before["fl"] + 10, 5.0, "commands held back from fl")
    assert watch.counted("fr") == before["fr"]
    since = time.monotonic()
    time.sleep(0.3)
    # can_bus repeats the safe frame of a board that waits for a command (command_timeout of
    # configs/can/driver.yaml), so fl still sees zero frames and only those
    held = {bytes(d) for _, d in boards.frames(can_id(NODE["fl"], MOTORS), since)}
    assert held <= {bytes(5)}, held
    assert {bytes(d) for _, d in boards.frames(can_id(NODE["fr"], MOTORS), since)} - {bytes(5)}
    boards.mute = set()
    watch.healthy()
    boards.silent = {6}  # an ODrive that is off
    watch.wait_states({"shoulder": BoardHealth.LOST, "elbow": BoardHealth.HEALTHY})
    boards.silent = set()
    watch.healthy()


def check_whole_stack(watch, boards, before):
    # the whole stack: safe frames, then a quiet bus while the manager goes on
    since = time.monotonic()
    cli("stop")
    watch.wait_states(dict.fromkeys(BOARDS, BoardHealth.STOPPED))
    time.sleep(0.5)
    quiet_from = time.monotonic()
    cli("status")
    time.sleep(1.5)
    assert [r for r in boards.rows if r[0] >= quiet_from] == [], "sent while stopped"
    for ident, data in SAFE_AT_START.items():
        assert boards.frames(ident, since)[-1][1] == data, hex(ident)
    cli("start")
    watch.healthy()
    since = time.monotonic()
    cli("restart")
    watch.healthy()
    for ident, data in SAFE_AT_START.items():
        assert data in [d for _, d in boards.frames(ident, since)], hex(ident)
    assert_unchanged(before, rates(watch, boards), [])


def check_a_dead_driver(watch, boards, launch, log):
    # the driver dies and is started again: the choice of boards is applied to the new one
    chosen = ["fr", "wrist"]
    cli("stop", *chosen)
    watch.wait_states(dict.fromkeys(chosen, BoardHealth.STOPPED))
    (old,) = container_of(launch)
    os.kill(old, signal.SIGKILL)
    wait_for(lambda: container_of(launch) not in ([], [old]), 20.0, "a new component container")
    died = time.monotonic()
    watch.healthy([n for n in BOARDS if n not in chosen], 40.0)
    wait_for(
        lambda: any("applied again" in r["detail"] for r in log_rows(log)),
        20.0,
        "the choice applied again",
    )
    watch.wait_states(dict.fromkeys(chosen, BoardHealth.STOPPED))
    time.sleep(1.0)
    quiet_from = time.monotonic()
    time.sleep(1.0)
    for name in chosen:
        assert boards.sent_to(name, quiet_from) == [], name
    assert boards.sent_to("fl", quiet_from)
    print(f"choice applied again {quiet_from - 1.0 - died:.1f} s after the new container")
    cli("start", *chosen)
    watch.healthy()


def check_log(folder):
    rows = log_rows(folder)
    assert {r["event"] for r in rows} == {"health", "command", "counts"}
    states = {r["state"] for r in rows if r["event"] == "health" and r["board"] == "fl"}
    assert {"healthy", "unhealthy", "stopped"} <= states, states
    details = [r["detail"] for r in rows if r["event"] == "command"]
    # a board of can0, the whole stack (each manager logs it as "all"), two boards of can1
    wanted = ["stop fr", "restart all", "restart wrist,base"]
    assert [d for d in wanted if d not in details] == [], details
    counted = [r for r in rows if r["event"] == "counts" and r["board"] == "base"]
    assert any(int(r["rx_frames"]) > 50 and int(r["tx_frames"]) > 5 for r in counted)


@pytest.mark.limit(240)
def test_the_manager_beside_the_real_driver(ros, rover_boards, tmp_path):
    boards = rover_boards
    probe = Probe("manager_chain")
    watch = Watch(probe)
    with ros.running(probe), CanSystem(env={"HOME": str(tmp_path)}) as launch:
        # a wait that fails says where each heartbeat stops, what the supervisor shows and what
        # the launch files printed (why a driver did not come up)
        watch.explain = lambda: (
            f"{heartbeat_path(watch, boards)}\n{cli_text('status')}\n{launch.output()}"
        )
        watch.healthy(timeout=40.0)
        time.sleep(1.0)
        before = rates(watch, boards)
        assert min(before[0].values()) >= 3 and min(before[1].values()) >= 10, before

        check_status()
        check_one_board(watch, boards, before)
        check_several_boards(watch, boards, before)
        check_missing_heartbeat(watch, boards)
        check_whole_stack(watch, boards, before)
        check_a_dead_driver(watch, boards, launch, tmp_path / ".ros" / "can_log")
        assert launch.alive(), launch.output()
        launch.stop(signal.SIGINT, 20.0)
    check_log(tmp_path / ".ros" / "can_log")


@pytest.mark.limit(90)
def test_launch_arguments_reach_separate_processes(ros, rover_boards, tmp_path):
    probe = Probe("separate")
    watch = Watch(probe)
    can = ("composed:=false", "boards:=fr,fl")
    system = CanSystem(can, respawn=False, env={"HOME": str(tmp_path)})
    with ros.running(probe), system as launch:
        # wrist and base are on can1, a bus that stays down while no board of it is named
        stopped = dict.fromkeys(("br", "bl"), BoardHealth.STOPPED)
        watch.wait_states(
            {"fr": BoardHealth.HEALTHY, "fl": BoardHealth.HEALTHY, **stopped}, timeout=40.0
        )
        assert probe.messages("can/health", 1)[0].connected
        assert not {"wrist", "base"} & set(watch.boards())
        for name in ("br", "bl", "wrist", "base"):
            assert rover_boards.sent_to(name, 0.0) == [], name
        assert launch.alive(), launch.output()
        launch.stop(signal.SIGINT, 20.0)
