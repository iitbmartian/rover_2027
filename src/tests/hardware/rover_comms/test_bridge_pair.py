"""Two real bridges on this machine, made by render_bridge, one site per DDS domain.

The base runs link_echo and link_heartbeat, the rover link_probe. The heartbeat must reach the
rover, the probes must come back over the two lanes, and bridge_guard must see the running bridge.
Every ROS process is a subprocess with its own domain, so the test process takes no part.
"""

import json
import os
import shutil
import signal
import socket
import subprocess
from pathlib import Path

import pytest
from rover_comms import site_config
from rover_comms.render_bridge import load, render
from rover_comms.render_cyclone import cyclone_xml

PACKAGE = Path(__file__).resolve().parents[3] / "hardware" / "rover_comms"

pytestmark = [
    pytest.mark.ros,
    pytest.mark.limit(120),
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
    )
    if cyclone:
        e["CYCLONEDDS_URI"] = f"file://{cyclone}"
    return e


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
    procs = []

    def start(command, domain, name):
        log = open(tmp_path / f"{name}.log", "w")
        # own process group: ros2 run starts the node as a child, which must stop with it
        procs.append(
            subprocess.Popen(
                command,
                env=envs[domain],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        )

    for side, domain in (("rover", rover_domain), ("base", base_domain)):
        config = tmp_path / f"{side}.json5"
        config.write_text(json.dumps(render(link, site, side)))
        start(["zenoh-bridge-ros2dds", "-c", str(config)], domain, f"{side}_bridge")
    for node in ("link_echo", "link_heartbeat"):
        start(["ros2", "run", "rover_comms", node], base_domain, node)
    start(["ros2", "run", "rover_comms", "link_probe"], rover_domain, "link_probe")
    yield envs[rover_domain], envs[base_domain], tmp_path
    for p in procs:
        os.killpg(p.pid, signal.SIGTERM)
    for p in procs:
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def echo(environment, topic, kind, *options, timeout=30):
    command = ["ros2", "topic", "echo", "--once", *options, topic, kind]
    out = subprocess.run(command, env=environment, capture_output=True, text=True, timeout=timeout)
    return out.stdout


def test_heartbeat_crosses_and_probes_come_back(pair):
    rover, base, logs = pair
    try:
        beat = echo(
            rover, "/comms/heartbeat", "std_msgs/msg/Empty", "--qos-reliability", "best_effort"
        )
        assert "---" in beat
        # a known round trip means probes went out on one lane and came back; the level may still be
        # recovering from a slow start, by design, so it is not asserted here
        for _ in range(10):
            if float(echo(rover, "/comms/link_stats", STATS, "--field", "rtt_ms").split()[0]) > 0:
                break
        else:
            pytest.fail("no probe came back")
    except (subprocess.TimeoutExpired, IndexError, AssertionError):
        for log in sorted(logs.glob("*.log")):
            print(f"--- {log.name}\n{log.read_text()[-3000:]}")
        raise


def test_the_guard_refuses_a_second_bridge_on_a_domain_with_one(pair):
    rover, base, _ = pair
    echo(rover, "/comms/link_stats", STATS)  # probes are coming back: both bridges have routes
    guard = ["sh", str(PACKAGE / "scripts" / "bridge_guard.sh")]
    assert subprocess.run(guard, env=rover, capture_output=True).returncode == 1
    assert subprocess.run(guard, env=base, capture_output=True).returncode == 1
    nobody = dict(rover, ROS_DOMAIN_ID="7")
    assert subprocess.run(guard, env=nobody, capture_output=True).returncode == 0
