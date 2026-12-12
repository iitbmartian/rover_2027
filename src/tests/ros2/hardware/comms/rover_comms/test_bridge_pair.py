"""The whole radio path on this machine: two real bridges made by render_bridge, one site per DDS
domain, with the camera, e-stop and link nodes behind them.

The rover side runs the tiler, the servo node (with a fake board), the estop node, link_watchdog
and link_probe; the base side link_heartbeat and link_echo, and ros2 command line tools that stand
in for the dashboard and the operator.
"""

import json
import os
import shutil
import signal
import socket
import subprocess
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from fake_servo_board import FakeServoBoard
from rover_comms.bridge.render_bridge import load, render
from rover_comms.computers import site_config
from rover_comms.computers.render_cyclone import cyclone_xml
from rover_test_utils import wait_for

PACKAGE = Path(__file__).resolve().parents[5] / "hardware" / "comms" / "rover_comms"

pytestmark = [
    pytest.mark.ros,
    pytest.mark.limit(150),
    pytest.mark.skipif(not shutil.which("zenoh-bridge-ros2dds"), reason="no zenoh-bridge-ros2dds"),
]


STATS = "rover_msgs/msg/LinkStats"


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def env(domain, cyclone=None):
    """What /etc/rover/ros.env sets, for one site on this machine."""
    e = {k: v for k, v in os.environ.items() if k not in ("ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI")}
    e.update(
        ROS_DOMAIN_ID=str(domain),  # the bridge takes this over its domain setting
        RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
        ROS_AUTOMATIC_DISCOVERY_RANGE="SYSTEM_DEFAULT",
        PYTHONUNBUFFERED="1",  # the logs are read while the programs run
    )
    if cyclone:
        e["CYCLONEDDS_URI"] = f"file://{cyclone}"
    return e


def stop_daemons(environments):
    """The `ros2` commands start a daemon per domain. One left by an earlier run keeps a Cyclone
    file that is gone, and every command of this run would answer nothing."""
    for environment in environments:
        subprocess.run(["ros2", "daemon", "stop"], env=environment, capture_output=True, timeout=30)


@pytest.fixture
def pair(tmp_path):
    # its own pair, clear of 42 and 43, where an installed bridge of this machine may run
    rover_domain = 50 + os.getpid() % 25
    base_domain = rover_domain + 25
    site = {
        "network": "127.0.0.0/8",
        "interface": "lo",
        "sites": {
            "rover": {
                "domain": rover_domain,
                "router": "127.0.0.254",
                "hosts": {"r": {"ip": "127.0.0.1", "gateway": True}},
            },
            "base": {
                "domain": base_domain,
                "router": "127.0.0.254",
                "hosts": {"b": {"ip": "127.0.0.2", "gateway": True}},
            },
        },
    }
    site_config.check(site)
    link = load(PACKAGE / "config" / "link.yaml")
    for lane in link["link"]["lanes"]:
        lane["port"] = free_port()  # 7447 may be taken by an installed bridge
    # multicast off, the site's own computers as unicast peers: what the real computers use
    (tmp_path / "cyclonedds.xml").write_text(cyclone_xml(site, "r"))
    envs = {d: env(d, tmp_path / "cyclonedds.xml") for d in (rover_domain, base_domain)}
    stop_daemons(envs.values())
    board = FakeServoBoard(angle=90)
    local = tmp_path / "cameras_local.yaml"
    local.write_text(
        yaml.safe_dump(
            {
                "/**": {
                    "ros__parameters": {
                        "camera_names": ["cam1", "cam2"],
                        "cameras": {n: {"address": "127.0.0.1"} for n in ("cam1", "cam2")},
                        "servo_port": board.port,
                    }
                }
            }
        )
    )
    procs = {}

    def start(command, domain, name):
        log = open(tmp_path / f"{name}.log", "w")
        # own process group: ros2 run starts the node as a child, which must stop with it
        procs[name] = subprocess.Popen(
            command,
            env=envs[domain],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    for side, domain in (("rover", rover_domain), ("base", base_domain)):
        config = tmp_path / f"{side}.json5"
        config.write_text(json.dumps(render(link, site, side)))
        start(["zenoh-bridge-ros2dds", "-c", str(config)], domain, f"{side}_bridge")
    for node in ("link_echo", "link_heartbeat"):
        start(run("rover_comms", node, share("rover_comms", "comms.yaml")), base_domain, node)
    for package, node, files in (
        ("rover_comms", "link_probe", [share("rover_comms", "comms.yaml")]),
        ("rover_comms", "link_watchdog", [share("rover_comms", "comms.yaml")]),
        ("rover_safety", "estop", [share("rover_safety", "estop.yaml")]),
        ("rover_cameras", "camera_tiler", [share("rover_cameras", "cameras.yaml"), local]),
        ("rover_cameras", "camera_servo", [share("rover_cameras", "cameras.yaml"), local]),
    ):
        start(run(package, node, *files), rover_domain, node)

    def stop(name):
        process = procs.pop(name)
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)

    def listen(name, topic, kind):
        """A program at the base that stays subscribed, writing what it gets to <name>.log."""
        start(["stdbuf", "-oL", "ros2", "topic", "echo", topic, kind], base_domain, name)

    yield envs[rover_domain], envs[base_domain], board, stop, listen, tmp_path
    for name in list(procs):
        stop(name)
    stop_daemons(envs.values())
    board.close()


def share(package, file):
    return Path(get_package_share_directory(package)) / "config" / file


def run(package, node, *files):
    command = ["ros2", "run", package, node, "--ros-args"]
    for file in files:
        command += ["--params-file", str(file)]
    return command


def ros2(environment, *arguments, timeout=30):
    out = subprocess.run(
        ["ros2", *arguments], env=environment, capture_output=True, text=True, timeout=timeout
    )
    return out.stdout


def echo(environment, topic, kind, *options, timeout=30):
    command = ["ros2", "topic", "echo", "--once", *options, topic, kind]
    out = subprocess.run(command, env=environment, capture_output=True, text=True, timeout=timeout)
    if not out.stdout:
        print(f"echo {topic} gave nothing: {out.stderr[-500:]}")  # shown when the test fails
    return out.stdout


def round_trip(environment):
    """rtt_ms of comms/link_stats, -1 before the first reply or without an answer."""
    words = echo(environment, "/comms/link_stats", STATS, "--field", "rtt_ms").split()
    return float(words[0]) if words else -1.0


CAMERA_TOPICS = {
    "/cameras/tiled/compressed": "sensor_msgs/msg/CompressedImage",
    "/cameras/tiled/names": "std_msgs/msg/String",
    "/cameras/tiled/mode": "std_msgs/msg/Int32",
    "/cameras/joint_states": "sensor_msgs/msg/JointState",
}


def engaged(environment, *options):
    """safety/estop as one side sees it."""
    text = echo(environment, "/safety/estop", "std_msgs/msg/Bool", "--field", "data", *options)
    return text.split()[:1] == ["True"]


def seen(log):
    """The states a running `ros2 topic echo` printed, oldest first."""
    return [ln.split()[1] for ln in log.read_text().splitlines() if ln.startswith("data: ")]


def released(environment):
    text = echo(environment, "/safety/estop", "std_msgs/msg/Bool", "--field", "data")
    return text.split()[:1] == ["False"]


def jog(base):
    goal = "{camera: cam1, servo: 1, delta: 0.2}"
    return ros2(
        base, "action", "send_goal", "/cameras/jog_servo", "rover_msgs/action/JogCameraServo", goal
    )


def release(base):
    return ros2(
        base, "service", "call", "/safety/estop_request", "std_srvs/srv/SetBool", "{data: false}"
    )


def test_heartbeat_probes_cameras_and_estop_cross_the_bridge(pair):
    rover, base, board, stop, listen, logs = pair
    try:
        beat = echo(
            rover, "/comms/heartbeat", "std_msgs/msg/Empty", "--qos-reliability", "best_effort"
        )
        assert "---" in beat
        # a known round trip means probes went out on one lane and came back; the level may still be
        # recovering from a slow start, by design, so it is not asserted here
        wait_for(lambda: round_trip(rover) > 0, 60, "a probe to come back")

        # the composited feed arrives, with its camera names, on the video lane
        picture = echo(
            base,
            "/cameras/tiled/compressed",
            "sensor_msgs/msg/CompressedImage",
            "--qos-reliability",
            "best_effort",
            "--field",
            "format",
        )
        assert "jpeg" in picture
        names = echo(
            base, "/cameras/tiled/names", "std_msgs/msg/String",
            "--qos-durability", "transient_local", "--qos-reliability", "reliable",
        )  # fmt: skip
        assert "cam1,cam2" in names

        # what a dashboard at the base finds: the rover's names and types, unchanged
        topics = ros2(base, "topic", "list", "-t")
        for topic, kind in CAMERA_TOPICS.items():
            assert f"{topic} [{kind}]" in topics, topics
        services = ros2(base, "service", "list", "-t")
        assert "/cameras/select_mode [rover_msgs/srv/SelectCameraMode]" in services, services
        actions = ros2(base, "action", "list", "-t")
        assert "/cameras/jog_servo [rover_msgs/action/JogCameraServo]" in actions, actions
        # reliable at the base whatever the rover offers, so a subscriber of either kind gets it
        offered = ros2(base, "topic", "info", "-v", "/cameras/tiled/compressed")
        assert "Reliability: RELIABLE" in offered and "Durability: VOLATILE" in offered, offered
        for latched in ("/cameras/tiled/names", "/cameras/tiled/mode"):
            offered = ros2(base, "topic", "info", "-v", latched)
            assert "Durability: TRANSIENT_LOCAL" in offered, offered

        # a click from the base changes the mode on the rover
        answer = ros2(
            base,
            "service",
            "call",
            "/cameras/select_mode",
            "rover_msgs/srv/SelectCameraMode",
            "{x_norm: 0.25, y_norm: 0.5}",
        )
        assert "success=True" in answer and "camera='cam1'" in answer
        listen("mode", "/cameras/tiled/mode", "std_msgs/msg/Int32")
        wait_for(lambda: seen(logs / "mode.log")[-1:] == ["1"], 30, "the new mode at the base")
        listen("joints", "/cameras/joint_states", "sensor_msgs/msg/JointState")

        # the watchdog stopped the rover before the first beat crossed: release it from the base
        wait_for(lambda: "success=True" in release(base) and released(base), 30, "the release")
        assert "SUCCEEDED" in jog(base)
        assert board.angles[1] == 101  # 0.2 rad is 11 degrees, walked in steps
        assert all(abs(to - start) <= 5 for _, start, to in board.moves)
        joints = logs / "joints.log"
        wait_for(lambda: "cam1_pan" in joints.read_text(), 30, "the servo angle at the base")
        listen("operator", "/safety/estop", "std_msgs/msg/Bool")
        wait_for(lambda: "false" in seen(logs / "operator.log"), 20, "the release at the base")

        # the base goes quiet: the rover stops itself, and no servo moves
        stop("link_heartbeat")
        wait_for(lambda: engaged(rover), 20, "the e-stop after the heartbeat ended")
        # a station that stays subscribed sees the stop. A new `echo --once` there may not: the
        # bridge carries a topic only while someone listens, and first hands out what it last saw
        wait_for(lambda: seen(logs / "operator.log")[-1:] == ["true"], 20, "the stop at the base")
        moves = len(board.moves)
        assert "ABORTED" in jog(base)
        assert len(board.moves) == moves
    except (subprocess.TimeoutExpired, IndexError, AssertionError):
        for log in sorted(logs.glob("*.log")):
            print(f"--- {log.name}\n{log.read_text()[-3000:]}")
        raise


def test_the_guard_refuses_a_second_bridge_on_a_domain_with_one(pair):
    rover, base, *_ = pair
    echo(rover, "/comms/link_stats", STATS)  # probes are coming back: both bridges have routes
    guard = ["sh", str(PACKAGE / "scripts" / "bridge_guard.sh")]
    assert subprocess.run(guard, env=rover, capture_output=True).returncode == 1
    assert subprocess.run(guard, env=base, capture_output=True).returncode == 1
    nobody = dict(rover, ROS_DOMAIN_ID="7")
    assert subprocess.run(guard, env=nobody, capture_output=True).returncode == 0
