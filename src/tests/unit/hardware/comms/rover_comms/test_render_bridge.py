"""The bridge configurations made from link.yaml and site.yaml, and the files that go with them."""

import copy
import json
import re
import subprocess
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_comms.bridge.render_bridge import SIDES, check, check_lanes, load, main, render

PACKAGE = Path(__file__).resolve().parents[5] / "hardware" / "comms" / "rover_comms"
CONFIGS = Path(__file__).resolve().parents[6] / "configs" / "comms"
LINK = CONFIGS / "link.yaml"
SITE = CONFIGS / "site.yaml"
# the installer runs the renderers from here, all in one folder
INSTALLED = Path(get_package_share_directory("rover_comms")) / "scripts"

pytestmark = pytest.mark.unit


def data(**link):
    d = load(LINK)
    d["link"].update(link)
    return d


def site():
    return yaml.safe_load(SITE.read_text())


def ros2dds(side, **link):
    return render(data(**link), site(), side)["plugins"]["ros2dds"]


def test_what_one_side_sends_the_other_receives():
    r, b = ros2dds("rover")["allow"], ros2dds("base")["allow"]
    assert r["publishers"] == b["subscribers"] and b["publishers"] == r["subscribers"]
    assert r["service_servers"] == b["service_clients"]
    assert "/cameras/select_mode" in r["service_servers"]
    assert r["action_servers"] == b["action_clients"] == ["/cameras/jog_servo"]


def test_every_listed_topic_is_allowed_on_both_sides():
    names = {t["name"] for t in data()["topics"]}
    for side in SIDES:
        a = ros2dds(side)["allow"]
        assert set(a["publishers"]) | set(a["subscribers"]) == names


def test_the_probe_goes_out_and_comes_back():
    r, b = ros2dds("rover")["allow"], ros2dds("base")["allow"]
    assert "/comms/probe" in r["publishers"] and "/comms/probe" in b["subscribers"]
    assert "/comms/probe_echo" in b["publishers"] and "/comms/probe_echo" in r["subscribers"]
    assert "/comms/link_stats" in r["publishers"]


def test_patterns_are_anchored_and_do_not_match_a_longer_name():
    stop = next(p for p in ros2dds("base")["pub_priorities"] if "cmd_vel_teleop" in p)
    pattern = stop.split("=")[0]
    assert pattern.startswith("^") and pattern.endswith("$")
    assert re.search(pattern, "/cmd_vel_teleop")
    assert not re.search(pattern, "/cmd_vel_teleop_raw")
    mode = next(
        p for p in ros2dds("rover")["pub_priorities"] if "steer_mode=" in p or "steer_mode$" in p
    )
    assert not re.search(mode.split("=")[0], "/mobility/steer_modes")


def test_priorities_express_and_caps():
    base = ros2dds("base")
    assert any("cmd_vel_teleop" in p and p.endswith("=2:express") for p in base["pub_priorities"])
    assert base["pub_max_frequencies"] == []  # never cap commands
    rover = ros2dds("rover")
    assert any("wheel_odom" in p and p.endswith("=10") for p in rover["pub_max_frequencies"])


def test_each_side_runs_in_its_own_sites_domain():
    assert ros2dds("rover")["domain"] == 42 and ros2dds("base")["domain"] == 43


def test_blocking_is_off_unless_asked():
    assert ros2dds("rover")["reliable_routes_blocking"] is False
    assert ros2dds("rover", reliable_routes_blocking=True)["reliable_routes_blocking"]


def test_video_has_its_own_lane_and_is_capped():
    lanes = {ln["name"]: ln for ln in load(LINK)["link"]["lanes"]}
    video = next(t for t in load(LINK)["topics"] if t["name"] == "/cameras/tiled/compressed")
    assert video["priority"] in range(6, 8) and lanes["video"]["prio"] == "6-7"
    assert video["max_hz"] == 10
    images = [t["name"] for t in load(LINK)["topics"] if t["name"].endswith("compressed")]
    assert images == ["/cameras/tiled/compressed"]  # no raw camera crosses the radio


def test_three_lanes_the_rover_listens_the_base_connects_to_the_rover_gateway():
    rover, base = render(data(), site(), "rover"), render(data(), site(), "base")
    assert rover["listen"]["endpoints"] == [
        "tls/0.0.0.0:7447?prio=1-3#dscp=0xb8",
        "tls/0.0.0.0:7448?prio=4-5#dscp=0x48",
        "tls/0.0.0.0:7449?prio=6-7#dscp=0x28",
    ]
    assert base["connect"]["endpoints"] == [
        "tls/192.0.2.101:7447?prio=1-3#dscp=0xb8",
        "tls/192.0.2.101:7448?prio=4-5#dscp=0x48",
        "tls/192.0.2.101:7449?prio=6-7#dscp=0x28",
    ]
    assert "connect" not in rover
    assert base["listen"]["endpoints"] == []  # else a router opens 7447 on the base too
    for config in (rover, base):
        assert config["transport"]["unicast"]["max_links"] == 3
        assert config["transport"]["link"]["tx"]["lease"] == 3000
        assert config["scouting"]["multicast"]["enabled"] is False
        assert config["transport"]["link"]["tls"]["enable_mtls"]


def test_moving_the_rover_gateway_moves_where_the_base_connects():
    s = site()
    del s["sites"]["rover"]["hosts"]["nuc"]["gateway"]
    s["sites"]["rover"]["hosts"]["rpi"]["gateway"] = True
    assert render(data(), s, "base")["connect"]["endpoints"][0].startswith("tls/192.0.2.103:")


def test_without_lanes_there_is_one_plain_link():
    d = data(port=7447, tls=False)
    del d["link"]["lanes"], d["link"]["lease_ms"]
    rover = render(d, site(), "rover")
    assert rover["listen"]["endpoints"] == ["tcp/0.0.0.0:7447"]
    assert rover["transport"] == {"unicast": {"max_links": 1}}


def test_tls_uses_each_sides_own_key_and_requires_the_peer_certificate():
    rover, base = render(data(tls=True), site(), "rover"), render(data(tls=True), site(), "base")
    assert all(
        e.startswith("tls/") for e in rover["listen"]["endpoints"] + base["connect"]["endpoints"]
    )
    r, b = rover["transport"]["link"]["tls"], base["transport"]["link"]["tls"]
    assert r["enable_mtls"] and b["enable_mtls"]
    assert r["listen_private_key"].endswith("rover.key") and "connect_private_key" not in r
    assert b["connect_private_key"].endswith("base.key") and "listen_private_key" not in b
    assert "ca.key" not in str(rover) + str(base)
    assert rover["transport"]["link"]["tx"]["lease"] == 3000  # TLS does not drop the lease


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
def test_a_wrong_topic_is_refused(bad):
    with pytest.raises(ValueError):
        check({"topics": [bad]})


def test_a_topic_listed_twice_is_refused():
    t = {"name": "/a", "from": "rover"}
    with pytest.raises(ValueError):
        check({"topics": [t, dict(t)]})


LANES = load(LINK)["link"]["lanes"]


@pytest.mark.parametrize(
    "edit",
    [
        lambda ln: ln[1].update(prio="5-5"),  # 4 on no lane
        lambda ln: ln[1].update(prio="3-5"),  # 3 on two lanes
        lambda ln: ln[1].update(prio="7-4"),
        lambda ln: ln[1].update(prio="0-7"),
        lambda ln: ln[1].update(port=7447),  # one port for two lanes
        lambda ln: ln[0].update(dscp=0xB9),  # touches the ECN bits
        lambda ln: ln[0].update(dscp=0x100),
        lambda ln: ln[0].update(tos=0xB8),
    ],
)
def test_wrong_lanes_are_refused(edit):
    lanes = copy.deepcopy(LANES)
    edit(lanes)
    with pytest.raises(ValueError):
        check_lanes(lanes)


def test_the_shipped_lanes_cover_every_priority():
    check_lanes(LANES)


def test_the_environment_and_service_files_hold_together():
    assert "rmem_max" in (CONFIGS / "60-ros.conf").read_text()
    unit = (PACKAGE / "systemd" / "rover-bridge.service").read_text()
    assert "Restart=always" in unit and "source /etc/rover/ros.env" in unit
    assert "bridge_guard.sh" in unit
    assert (
        "StartLimitIntervalSec=0" in unit
    )  # the guard may refuse for a while; systemd must keep trying
    assert yaml.safe_load((CONFIGS / "comms.yaml").read_text())["link_probe"]


@pytest.mark.parametrize("script", ["make_certs.sh", "install_comms.sh", "bridge_guard.sh"])
def test_scripts_have_valid_shell_syntax(script):
    assert subprocess.run(["sh", "-n", str(PACKAGE / "scripts" / script)]).returncode == 0


def test_the_install_script_does_not_need_ros2_on_the_sudo_path():
    script = (PACKAGE / "scripts" / "install_comms.sh").read_text()
    code = [line for line in script.splitlines() if not line.startswith(("#", "echo"))]
    assert "ros2 " not in "\n".join(code)


def test_every_script_the_installer_runs_by_path_is_installed_next_to_it():
    setup = (PACKAGE / "setup.py").read_text()
    script = (PACKAGE / "scripts" / "install_comms.sh").read_text()
    for name in re.findall(r"\$SHARE/scripts/(\w+)\.py", script):
        assert f"/{name}.py" in setup


def test_the_renderer_runs_by_path_with_nothing_but_python_and_yaml(tmp_path):
    out = tmp_path / "bridge.json5"
    command = [
        "python3",
        str(INSTALLED / "render_bridge.py"),
        "base",
        "--link",
        str(LINK),
        "--site",
        str(SITE),
        "--out",
        str(out),
    ]
    env = {"PATH": "/usr/bin:/bin"}  # what sudo leaves: no ROS, no PYTHONPATH
    assert subprocess.run(command, env=env, cwd=tmp_path).returncode == 0
    assert '"mode": "router"' in out.read_text()


@pytest.mark.parametrize("kind", ["services", "actions"])
@pytest.mark.parametrize("bad", [{"name": "/a"}, {"name": "a", "server": "rover"}])
def test_a_wrong_service_or_action_is_refused(kind, bad):
    with pytest.raises(ValueError):
        check({kind: [bad]})


def test_the_installer_allows_the_restart_and_nothing_else():
    script = (PACKAGE / "scripts" / "install_comms.sh").read_text()
    command = yaml.safe_load((CONFIGS / "comms.yaml").read_text())
    restart = command["bridge_supervisor"]["ros__parameters"]["restart_command"]
    assert restart[:2] == ["sudo", "-n"]
    assert f"NOPASSWD: {' '.join(restart[2:])}\"" in script
    assert "visudo -cqf" in script


def test_the_shipped_link_is_encrypted_and_only_the_bench_site_turns_it_off():
    assert load(LINK)["link"]["tls"] is True
    bench = yaml.safe_load((CONFIGS / "site_bench.yaml").read_text())
    config = render(data(), bench, "rover")
    assert "tls" not in config["transport"]["link"]
    assert all(e.startswith("tcp/") for e in config["listen"]["endpoints"])
    assert "tls" not in site()


def render_with_keys_in(folder, tmp_path, site_file=SITE):
    link = yaml.safe_load(LINK.read_text())
    link["link"]["cert_dir"] = str(folder)
    path = tmp_path / "link.yaml"
    path.write_text(yaml.safe_dump(link))
    command = ["python3", str(INSTALLED / "render_bridge.py"), "rover", "--link", str(path)]
    command += ["--site", str(site_file), "--require-keys", "--out", str(tmp_path / "b.json5")]
    return subprocess.run(command, capture_output=True, text=True, env={"PATH": "/usr/bin:/bin"})


def test_a_gateway_without_its_keys_is_refused_before_anything_is_installed(tmp_path):
    keys = tmp_path / "keys"
    keys.mkdir()
    refused = render_with_keys_in(keys, tmp_path)
    assert refused.returncode != 0 and "make_certs.sh" in refused.stderr
    assert not (tmp_path / "b.json5").exists()
    for name in ("ca.pem", "rover.key", "rover.pem"):
        (keys / name).write_text("x")
    found = render_with_keys_in(keys, tmp_path)
    assert found.returncode == 0
    assert sorted(found.stdout.split()) == [
        str(keys / n) for n in ("ca.pem", "rover.key", "rover.pem")
    ]


def test_a_bench_site_needs_no_keys(tmp_path):
    bench = render_with_keys_in(tmp_path / "none", tmp_path, CONFIGS / "site_bench.yaml")
    assert bench.returncode == 0 and bench.stdout == ""


def test_the_installer_checks_the_keys_and_lets_the_service_read_them():
    script = (PACKAGE / "scripts" / "install_comms.sh").read_text()
    assert "--require-keys" in script and 'chown "$RUN_AS" "$FILE"' in script
    # make_certs.sh writes every file for its owner only; the service is not root
    assert 'chmod 644 "$FILE"' in script and 'chmod 600 "$FILE"' in script
    assert script.index("--require-keys") < script.index("install -d /etc/rover")


# 7: a certificate that ends in the middle of a season takes the link down
def test_the_certificates_outlast_a_season(tmp_path):
    made = subprocess.run(
        ["sh", str(PACKAGE / "scripts" / "make_certs.sh"), "127.0.0.1", str(tmp_path)],
        capture_output=True,
        text=True,
    )
    assert made.returncode == 0 and "valid until" in made.stdout
    for name, days in (("ca.pem", 3000), ("rover.pem", 1000), ("base.pem", 1000)):
        command = ["openssl", "x509", "-noout", "-in", str(tmp_path / name)]
        command += ["-checkend", str(days * 86400)]
        assert subprocess.run(command, capture_output=True).returncode == 0, name


def arguments(site_file=SITE, link=LINK):
    return ["rover", "--link", str(link), "--site", str(site_file)]


def test_the_command_prints_the_configuration_or_writes_it_to_a_file(tmp_path, capsys):
    main(arguments())
    printed = json.loads(capsys.readouterr().out)
    assert printed == render(data(), site(), "rover")
    main([*arguments(), "--out", str(tmp_path / "b.json5")])
    assert json.loads((tmp_path / "b.json5").read_text()) == printed
    assert capsys.readouterr().out == ""


def test_the_command_lists_the_keys_and_stops_when_one_is_missing(tmp_path, capsys):
    link = yaml.safe_load(LINK.read_text())
    link["link"]["cert_dir"] = str(tmp_path)
    path, out = tmp_path / "link.yaml", tmp_path / "b.json5"
    path.write_text(yaml.safe_dump(link))
    command = [*arguments(link=path), "--require-keys", "--out", str(out)]
    keys = [tmp_path / name for name in ("ca.pem", "rover.key", "rover.pem")]
    for key in keys[:2]:
        key.write_text("x")
    with pytest.raises(SystemExit, match=r"missing: \S+rover\.pem\. "):
        main(command)
    assert not out.exists()
    keys[2].write_text("x")
    main(command)
    assert sorted(capsys.readouterr().out.split()) == [str(key) for key in keys]
    assert out.exists()


def test_the_command_refuses_a_missing_file_and_keys_without_an_output(tmp_path, capsys):
    with pytest.raises(SystemExit, match="render_bridge: .*none.yaml"):
        main(arguments(link=tmp_path / "none.yaml"))
    with pytest.raises(SystemExit):
        main([*arguments(), "--require-keys"])
    assert "--require-keys needs --out" in capsys.readouterr().err
