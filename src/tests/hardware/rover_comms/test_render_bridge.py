"""The bridge configurations made from config/link.yaml, and the files that go with them."""

import re
import subprocess
from pathlib import Path
from xml.etree import ElementTree

import pytest
import yaml
from rover_comms.render_bridge import SIDES, check, load, render

PACKAGE = Path(__file__).resolve().parents[3] / "hardware" / "rover_comms"
LINK = PACKAGE / "config" / "link.yaml"

pytestmark = pytest.mark.unit


def data(**link):
    d = load(LINK)
    d["link"].update(link)
    return d


def test_what_one_side_sends_the_other_receives():
    d = data()
    rover, base = render(d, "rover"), render(d, "base")
    r, b = rover["plugins"]["ros2dds"]["allow"], base["plugins"]["ros2dds"]["allow"]
    assert r["publishers"] == b["subscribers"] and b["publishers"] == r["subscribers"]
    assert r["service_servers"] == b["service_clients"] == ["/mobility/arm"]


def test_every_listed_topic_is_allowed_on_both_sides():
    d = data()
    names = {t["name"] for t in d["topics"]}
    for side in SIDES:
        a = render(d, side)["plugins"]["ros2dds"]["allow"]
        assert set(a["publishers"]) | set(a["subscribers"]) == names


def test_patterns_are_anchored_and_do_not_match_a_longer_name():
    ros2dds = render(data(), "base")["plugins"]["ros2dds"]
    stop = next(p for p in ros2dds["pub_priorities"] if "estop_request" in p)
    pattern = stop.split("=")[0]
    assert pattern.startswith("^") and pattern.endswith("$")
    assert re.search(pattern, "/mobility/estop_request")
    assert not re.search(pattern, "/mobility/estop_request_raw")
    rover = render(data(), "rover")["plugins"]["ros2dds"]
    estop = next(p for p in rover["pub_priorities"] if p.endswith("=1"))
    assert not re.search(
        estop.split("=")[0], "/mobility/estop_request"
    )  # estop does not match estop_request


def test_priorities_express_and_caps():
    base = render(data(), "base")["plugins"]["ros2dds"]
    assert any("cmd_vel" in p and p.endswith("=2:express") for p in base["pub_priorities"])
    assert base["pub_max_frequencies"] == []  # never cap commands
    rover = render(data(), "rover")["plugins"]["ros2dds"]
    assert any("wheel_odom" in p and p.endswith("=10") for p in rover["pub_max_frequencies"])


def test_blocking_is_off_unless_asked():
    assert render(data(), "rover")["plugins"]["ros2dds"]["reliable_routes_blocking"] is False
    assert render(data(reliable_routes_blocking=True), "rover")["plugins"]["ros2dds"][
        "reliable_routes_blocking"
    ]


def test_plain_tcp_has_no_tls_block_and_the_rover_listens():
    rover, base = render(data(), "rover"), render(data(rover_ip="192.168.1.10"), "base")
    assert rover["listen"]["endpoints"] == ["tcp/0.0.0.0:7447"] and "connect" not in rover
    assert base["connect"]["endpoints"] == ["tcp/192.168.1.10:7447"] and "listen" not in base
    assert "transport" not in rover and rover["scouting"]["multicast"]["enabled"] is False


def test_tls_uses_each_sides_own_key_and_requires_the_peer_certificate():
    rover, base = render(data(tls=True), "rover"), render(data(tls=True), "base")
    assert rover["listen"]["endpoints"][0].startswith("tls/")
    assert base["connect"]["endpoints"][0].startswith("tls/")
    r, b = rover["transport"]["link"]["tls"], base["transport"]["link"]["tls"]
    assert r["enable_mtls"] and b["enable_mtls"]
    assert r["listen_private_key"].endswith("rover.key") and "connect_private_key" not in r
    assert b["connect_private_key"].endswith("base.key") and "listen_private_key" not in b
    assert "ca.key" not in str(rover) + str(base)


@pytest.mark.parametrize(
    "bad",
    [
        {"name": "/a", "from": "moon"},
        {"name": "a", "from": "rover"},
        {"name": "/a", "from": "rover", "priority": 9},
        {"name": "/a", "from": "rover", "max_hz": 0},
        {"name": "/a", "from": "rover", "speed": 1},
    ],
)
def test_a_wrong_link_file_is_refused(bad):
    with pytest.raises(ValueError):
        check({"topics": [bad]})


def test_a_topic_listed_twice_is_refused():
    t = {"name": "/a", "from": "rover"}
    with pytest.raises(ValueError):
        check({"topics": [t, dict(t)]})


def test_the_environment_and_service_files_hold_together():
    xml = ElementTree.parse(PACKAGE / "config" / "cyclonedds.xml")
    # on loopback only, or a node that starts after the bridge is never discovered
    assert xml.find(".//Interfaces/NetworkInterface").get("name") == "lo"
    env = (PACKAGE / "config" / "ros.env").read_text()
    for line in (
        "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp",
        "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
        "ROS_DOMAIN_ID=",
    ):
        assert line in env
    assert (
        "ROS_DISTRO" in env or "setup.bash" in env
    )  # the bridge needs ROS_DISTRO from the setup file
    assert "rmem_max" in (PACKAGE / "config" / "60-ros.conf").read_text()
    unit = (PACKAGE / "systemd" / "rover-bridge.service").read_text()
    assert "Restart=always" in unit and "source /etc/rover/ros.env" in unit
    assert yaml.safe_load((PACKAGE / "config" / "comms.yaml").read_text())["link_watchdog"]


@pytest.mark.parametrize("script", ["make_certs.sh", "install_comms.sh"])
def test_scripts_have_valid_shell_syntax(script):
    assert subprocess.run(["sh", "-n", str(PACKAGE / "scripts" / script)]).returncode == 0


def test_the_install_script_does_not_need_ros2_on_the_sudo_path():
    script = (PACKAGE / "scripts" / "install_comms.sh").read_text()
    code = [line for line in script.splitlines() if not line.startswith(("#", "echo"))]
    assert "ros2 " not in "\n".join(code)


def test_the_renderer_runs_by_path_with_nothing_but_python_and_yaml(tmp_path):
    out = tmp_path / "bridge.json5"
    command = [
        "python3",
        str(PACKAGE / "rover_comms" / "render_bridge.py"),
        "rover",
        "--link",
        str(LINK),
    ]
    env = {"PATH": "/usr/bin:/bin"}  # what sudo leaves: no ROS, no PYTHONPATH
    assert subprocess.run([*command, "--out", str(out)], env=env, cwd=tmp_path).returncode == 0
    assert '"mode": "router"' in out.read_text()
