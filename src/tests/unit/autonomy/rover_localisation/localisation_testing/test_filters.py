"""Every algorithm of a comparison is launched alike, and the run itself owns what is shared."""

import os
import sys
import time

import pytest
from localisation_testing.filters import (
    ALGORITHMS,
    START_TOPIC,
    chain_command,
    chain_input,
    gps_command,
    instances,
    label_of,
    launch_command,
    session_members,
    start,
    stop,
)
from localisation_testing.sim_compare import sim_command
from localisation_testing.simulators import SIMULATORS, unity_command

pytestmark = pytest.mark.unit


def test_the_six_algorithms_are_there_each_with_its_own_package():
    assert list(ALGORITHMS) == ["ekf", "ukf", "ukf_custom", "aekf", "aekf_paper", "histogram"]
    assert len({a.package for a in ALGORITHMS.values()}) == 6


@pytest.mark.parametrize("name", ALGORITHMS)
def test_no_filter_starts_the_chain_the_gps_conversion_or_the_transform(name):
    command = launch_command(name, imu=True, gps=True)
    assert {"wheel_chain:=false", "publish_tf:=false", "gps_conversion:=false"} <= set(command)
    assert f"odom_topic:=/compare/{name}" in command
    assert {"use_imu:=true", "use_gps:=true"} <= set(command)


def test_sensors_are_off_unless_asked_for():
    command = launch_command("ukf")
    assert {"use_imu:=false", "use_gps:=false", "use_sim_time:=false"} <= set(command)


@pytest.mark.parametrize("mode", ["individual_wheels", "wheel_odometry"])
def test_the_wheel_input_reaches_the_chain_and_every_filter(mode):
    assert f"wheel_input:={mode}" in chain_command(wheel_input=mode)
    assert f"wheel_input:={mode}" in launch_command("ekf", wheel_input=mode)
    assert "wheel_input:=individual_wheels" in launch_command("ekf")
    assert "wheel_input:=individual_wheels" in chain_command()


def test_the_run_starts_the_chain_and_the_gps_conversion():
    assert "noisy_wheels:=true" in chain_command(noisy=True)
    command = gps_command()
    assert f"odom_topic:={START_TOPIC}" in command and "gps_topic:=/gps/fix" in command


def test_the_base_settings_of_a_run_reach_everything_it_starts():
    wanted = "base_config_file:=/tmp/run_base.yaml"
    commands = [
        launch_command("ekf", base="/tmp/run_base.yaml"),
        chain_command(base="/tmp/run_base.yaml"),
        gps_command(base="/tmp/run_base.yaml"),
        sim_command("flat", base="/tmp/run_base.yaml"),
    ]
    assert all(wanted in command for command in commands)
    assert not any("base_config_file" in part for part in launch_command("ekf") + chain_command())


def test_stop_ends_everything_a_command_started(tmp_path):
    mark = tmp_path / "child"
    program = (
        "import subprocess, sys, time\n"
        "p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
        f"open({str(mark)!r}, 'w').write(str(p.pid))\n"
        "time.sleep(60)\n"
    )
    process = start([sys.executable, "-c", program])
    deadline = time.monotonic() + 10
    while not (mark.exists() and mark.read_text()) and time.monotonic() < deadline:
        time.sleep(0.05)
    stop([process], patience=5)
    assert process.poll() is not None
    child = int(mark.read_text())
    deadline = time.monotonic() + 5
    while os.path.exists(f"/proc/{child}") and time.monotonic() < deadline:
        time.sleep(0.05)
    state = f"/proc/{child}/stat"
    assert not os.path.exists(state) or open(state).read().split()[2] == "Z"


def test_stop_also_ends_what_left_the_process_group_of_its_command(tmp_path):
    # as the Gazebo server does, whose launch ends without it
    mark = tmp_path / "child"
    program = (
        "import subprocess, sys\n"
        "p = subprocess.Popen([sys.executable, '-c', "
        "'import signal, time; signal.signal(2, 1); signal.signal(15, 1); time.sleep(60)'], "
        "process_group=0)\n"
        f"open({str(mark)!r}, 'w').write(str(p.pid))\n"
    )
    process = start([sys.executable, "-c", program])
    process.wait(10)  # the command itself has ended
    child = int(mark.read_text())
    assert child in session_members(process.pid)
    stop([process], patience=1)
    deadline = time.monotonic() + 5
    state = f"/proc/{child}/stat"
    while os.path.exists(state) and open(state).read().split()[2] != "Z":
        assert time.monotonic() < deadline, "the child is still running"
        time.sleep(0.05)


def test_unity_runs_the_drive_stack_and_the_endpoint_on_the_real_clock(monkeypatch):
    monkeypatch.delenv("UNITY_ROS_IP", raising=False)
    command = unity_command()
    assert command[:4] == ["ros2", "launch", "rover_bringup", "mobility.launch.py"]
    assert {"domain:=unity", "input:=none", "use_sim_time:=false", "ros_ip:=127.0.0.1"} <= set(
        command
    )
    assert "unity_control:=setpoint" in command
    monkeypatch.setenv("UNITY_ROS_IP", "10.1.2.3")
    assert "ros_ip:=10.1.2.3" in unity_command()
    assert not SIMULATORS["unity"].sim_time and SIMULATORS["gazebo"].sim_time


def test_the_filter_is_told_when_the_wheels_carry_the_test_noise():
    assert "noisy_wheels:=true" in launch_command("ekf", noisy=True)
    assert "noisy_wheels:=false" in launch_command("ekf")


def test_one_wheel_input_keeps_the_names_and_two_give_every_algorithm_a_copy_for_each():
    (one,) = instances(["ekf"], ["wheel_odometry"])
    assert (one.key, one.suffix) == ("ekf", "")
    keys = [
        (f.key, f.suffix)
        for f in instances(["ekf", "aekf"], ["individual_wheels", "wheel_odometry"])
    ]
    assert keys == [
        ("ekf_individual_wheels", "_individual_wheels"),
        ("ekf_wheel_odometry", "_wheel_odometry"),
        ("aekf_individual_wheels", "_individual_wheels"),
        ("aekf_wheel_odometry", "_wheel_odometry"),
    ]


def test_a_copy_has_its_own_estimate_topic_and_node_name():
    command = launch_command("ekf", wheel_input="wheel_odometry", key="ekf_wheel_odometry")
    assert "odom_topic:=/compare/ekf_wheel_odometry" in command
    assert "name_suffix:=_wheel_odometry" in command
    assert not any(part.startswith("name_suffix") for part in launch_command("ekf"))


def test_the_chain_serves_the_one_input_or_both():
    assert chain_input(["wheel_odometry"]) == "wheel_odometry"
    assert chain_input(["individual_wheels", "wheel_odometry"]) == "both"
    assert "wheel_input:=both" in chain_command(wheel_input="both")


def test_a_copy_is_named_with_its_wheel_input_for_people():
    assert label_of("ekf") == "EKF (robot_localization)"
    assert label_of("aekf_wheel_odometry") == "Adaptive EKF, Sage-Husa, wheel odometry"
