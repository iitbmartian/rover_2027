"""The Cyclone file and ROS environment of each computer, made from configs/comms/site.yaml."""

import copy
import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import yaml
from rover_comms.computers import render_cyclone as rc

PACKAGE = Path(__file__).resolve().parents[5] / "hardware" / "comms" / "rover_comms"
CONFIGS = Path(__file__).resolve().parents[6] / "configs" / "comms"
TEMPLATE = (CONFIGS / "ros.env.in").read_text()

pytestmark = pytest.mark.unit


def site():
    return yaml.safe_load((CONFIGS / "site.yaml").read_text())


def peers(data, host):
    return [p.get("address") for p in ET.fromstring(rc.cyclone_xml(data, host)).findall(".//Peer")]


def test_peers_are_the_same_site_only():
    data = site()
    assert peers(data, "nuc") == ["localhost", "192.0.2.102", "192.0.2.103"]
    assert peers(data, "base1") == ["localhost", "192.0.2.112"]
    rover_ips = {h["ip"] for h in data["sites"]["rover"]["hosts"].values()}
    base_ips = {h["ip"] for h in data["sites"]["base"]["hosts"].values()}
    for host in data["sites"]["rover"]["hosts"]:
        assert not set(peers(data, host)) & base_ips
    for host in data["sites"]["base"]["hosts"]:
        assert not set(peers(data, host)) & rover_ips


def test_multicast_is_off_and_the_interface_is_named():
    xml = ET.fromstring(rc.cyclone_xml(site(), "rpi"))
    assert xml.find(".//AllowMulticast").text == "false"
    assert xml.find(".//Interfaces/NetworkInterface").get("name") == "eth0"
    assert xml.find(".//ParticipantIndex").text == "auto"
    assert xml.find(".//MaxAutoParticipantIndex").text == "60"
    assert xml.find(".//SocketReceiveBufferSize").get("min") == "10MB"


def test_adding_a_base_computer_changes_only_base_peer_lists():
    before = site()
    after = copy.deepcopy(before)
    after["sites"]["base"]["hosts"]["base3"] = {"ip": "192.0.2.23"}
    for h in ("nuc", "jetson", "rpi"):
        assert rc.cyclone_xml(before, h) == rc.cyclone_xml(after, h)
    assert "192.0.2.23" in peers(after, "base1") and "192.0.2.23" in peers(after, "base2")


def test_the_environment_carries_the_site_domain_and_the_host():
    env = rc.ros_env(TEMPLATE, site(), "base2")
    for line in (
        "export ROS_DOMAIN_ID=43",
        "export ROVER_HOST=base2",
        "export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT",  # discovery as cyclonedds.xml says
        "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp",
        "export CYCLONEDDS_URI=file:///etc/rover/cyclonedds.xml",
        "source /opt/ros/jazzy/setup.bash",  # the bridge needs ROS_DISTRO
    ):
        assert line in env
    assert "@" not in env
    assert "ROS_DOMAIN_ID=42" in rc.ros_env(TEMPLATE, site(), "nuc")


def test_a_template_without_the_placeholders_is_refused():
    with pytest.raises(ValueError):
        rc.ros_env("export ROS_DOMAIN_ID=42\n", site(), "nuc")


def test_it_writes_both_files_by_path_with_nothing_but_python_and_yaml(tmp_path):
    command = [
        "python3",
        str(PACKAGE / "rover_comms" / "computers" / "render_cyclone.py"),
        "jetson",
        "--site",
        str(CONFIGS / "site.yaml"),
        "--env-in",
        str(CONFIGS / "ros.env.in"),
        "--out-dir",
        str(tmp_path),
    ]
    assert subprocess.run(command, env={"PATH": "/usr/bin:/bin"}, cwd=tmp_path).returncode == 0
    assert "ROVER_HOST=jetson" in (tmp_path / "ros.env").read_text()
    ET.parse(tmp_path / "cyclonedds.xml")


def arguments(host):
    return [host, "--site", str(CONFIGS / "site.yaml"), "--env-in", str(CONFIGS / "ros.env.in")]


def test_the_command_prints_both_files_or_writes_them_to_a_new_folder(tmp_path, capsys):
    xml, env = rc.cyclone_xml(site(), "nuc"), rc.ros_env(TEMPLATE, site(), "nuc")
    rc.main(arguments("nuc"))
    assert capsys.readouterr().out == f"{xml}\n{env}"
    out = tmp_path / "new" / "folder"
    rc.main([*arguments("nuc"), "--out-dir", str(out)])
    assert (out / "cyclonedds.xml").read_text() == xml
    assert (out / "ros.env").read_text() == env


def test_the_command_refuses_a_computer_that_is_not_in_the_site_file():
    with pytest.raises(SystemExit, match="render_cyclone: moon is not in the site file"):
        rc.main(arguments("moon"))
