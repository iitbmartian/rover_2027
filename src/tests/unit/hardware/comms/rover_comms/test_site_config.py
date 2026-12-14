"""configs/comms/site.yaml: which computers exist, where, and what each runs."""

import copy
import ipaddress
import subprocess
from pathlib import Path

import pytest
import yaml
from rover_comms.computers import site_config

PACKAGE = Path(__file__).resolve().parents[5] / "hardware" / "comms" / "rover_comms"
CONFIGS = Path(__file__).resolve().parents[6] / "configs" / "comms"

pytestmark = pytest.mark.unit


def site(name="site.yaml"):
    return yaml.safe_load((CONFIGS / name).read_text())


@pytest.mark.parametrize("name", ["site.yaml", "site_bench.yaml"])
def test_the_shipped_site_files_are_valid(name):
    site_config.check(site(name))


def test_roles_and_placement():
    data = site()
    assert site_config.gateway(data, "rover")[0] == "nuc"
    assert site_config.gateway(data, "base")[0] == "base1"
    nuc = {"bridge_supervisor", "link_probe"}
    assert set(site_config.nodes(data, "nuc")) == nuc
    assert site_config.nodes(data, "rpi") == []


def test_the_supervisor_pings_the_base_gateway():
    # its router answers while the gateway PC is off, and the bridge was then restarted every minute
    data = site()
    assert site_config.supervisor_peer(data) == "192.0.2.111"
    hosts = data["sites"]["base"]["hosts"]
    hosts["base2"]["gateway"] = hosts["base1"].pop("gateway")
    assert site_config.supervisor_peer(data) == "192.0.2.112"


def test_a_host_may_name_its_own_interface():
    data = site()
    data["sites"]["rover"]["hosts"]["jetson"]["interface"] = "enP8p1s0"
    assert site_config.interface(data, "jetson") == "enP8p1s0"
    assert site_config.interface(data, "nuc") == "eth0"


def test_one_router_may_serve_both_sites_on_a_bench():
    data = site()
    data["sites"]["base"]["router"] = data["sites"]["rover"]["router"]
    site_config.check(data)


def test_two_heartbeats_are_allowed():
    data = site()
    data["sites"]["base"]["hosts"]["base2"]["nodes"] = ["link_heartbeat"]
    site_config.check(data)


def rover(d):
    return d["sites"]["rover"]


def base(d):
    return d["sites"]["base"]


@pytest.mark.parametrize(
    "edit",
    [
        lambda d: base(d).update(domain=42),  # one domain for both sites
        lambda d: base(d)["hosts"]["base2"].update(ip="192.0.2.101"),  # an address twice
        lambda d: base(d)["hosts"]["base2"].update(ip="10.0.0.5"),  # outside the network
        lambda d: base(d).update(router="192.0.2.112"),  # the router on a host's address
        lambda d: base(d)["hosts"]["base2"].update(gateway=True),  # two gateways
        lambda d: rover(d)["hosts"]["nuc"].pop("gateway"),  # none
        lambda d: rover(d)["hosts"].update(base1={"ip": "192.0.2.40"}),  # a name twice
        lambda d: d.update(max_participants=120),  # the port ranges of 42 and 43 touch
        lambda d: d["sites"].update(moon=d["sites"].pop("base")),
        lambda d: base(d)["hosts"]["base2"].update(nodes=["link_probe"]),  # a rover node
        lambda d: base(d)["hosts"]["base2"].update(nodes=["link_echo"]),  # gateway only
        lambda d: rover(d)["hosts"]["rpi"].update(nodes=["bridge_supervisor"]),  # gateway only
        lambda d: rover(d)["hosts"]["rpi"].update(nodes=["teleop"]),
        lambda d: rover(d)["hosts"]["nuc"].update(addr="192.0.2.50"),  # misspelt key
    ],
)
def test_bad_site_files_are_refused(edit):
    data = site()
    edit(data)
    with pytest.raises(ValueError):
        site_config.check(data)


def test_the_cli_runs_by_path_with_nothing_but_python_and_yaml():
    command = ["python3", str(PACKAGE / "rover_comms" / "computers" / "site_config.py"), "--site"]
    env = {"PATH": "/usr/bin:/bin"}  # what sudo leaves
    role = subprocess.run(
        [*command, str(CONFIGS / "site.yaml"), "role", "rpi"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert role.stdout.split() == ["rover", "member"]
    ips = subprocess.run(
        [*command, str(CONFIGS / "site.yaml"), "ips", "rover"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert ips.stdout.split() == ["192.0.2.101", "192.0.2.102", "192.0.2.103"]
    missing = subprocess.run([*command, str(CONFIGS / "site.yaml"), "role", "x"], env=env)
    assert missing.returncode != 0


def test_adding_a_base_computer_is_one_line():
    data = copy.deepcopy(site())
    data["sites"]["base"]["hosts"]["base3"] = {"ip": "192.0.2.23"}
    site_config.check(data)


@pytest.mark.parametrize("name", ["site.yaml", "site_bench.yaml"])
def test_the_shipped_site_files_hold_documentation_addresses_only(name):
    # the repository is public: the addresses of a real network stay out of it
    documentation = ("192.0.2.0/24", "198.51.100.0/24", "203.0.113.0/24")
    data = site(name)
    given = [s["router"] for s in data["sites"].values()]
    given += [h["ip"] for s in data["sites"].values() for h in s["hosts"].values()]
    nets = [ipaddress.ip_network(n) for n in documentation]
    assert all(any(ipaddress.ip_address(a) in n for n in nets) for a in given), given
