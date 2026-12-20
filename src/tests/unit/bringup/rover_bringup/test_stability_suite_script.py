"""run_stability_suite.sh takes its simulator with it when stopped. A fake `ros2` stands in."""

import os
import signal
import subprocess
from pathlib import Path

import pytest
from rover_test_utils import wait_for

pytestmark = pytest.mark.unit

SCRIPT = Path(__file__).parents[3] / "sim" / "checks" / "run_stability_suite.sh"

# `launch` leaves a server that ignores SIGINT, `run` is a suite that is still going
FAKE_ROS2 = """#!/bin/bash
case $1 in
  launch)
    echo "$@" > "$FAKE_DIR/launch_arguments"
    bash -c 'trap "" INT; echo $$ > "$FAKE_DIR/server"; exec sleep 60' & wait ;;
  service) echo "name='wheel_pid_controller', state='active'" ;;
  run) touch "$FAKE_DIR/suite"; exec sleep 60 ;;
esac
"""


def running(pid):
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except FileNotFoundError:
        return False


@pytest.mark.limit(90)
def test_a_timed_out_stability_suite_leaves_no_simulator(tmp_path):
    fake = tmp_path / "ros2"
    fake.write_text(FAKE_ROS2)
    fake.chmod(0o755)
    env = {
        **os.environ,
        "PATH": f"{tmp_path}{os.pathsep}{os.environ['PATH']}",
        "FAKE_DIR": str(tmp_path),
        "OUT_DIR": str(tmp_path / "out"),
    }
    script = subprocess.Popen(["bash", str(SCRIPT), "flat.sdf"], env=env, start_new_session=True)
    server = None
    try:
        wait_for((tmp_path / "suite").exists, 20, "the suite to start")
        launched = (tmp_path / "launch_arguments").read_text().split()
        assert launched[1].endswith("sim_stack.launch.py"), launched  # sim, brake and drive stack
        assert launched[2:] == ["world:=flat.sdf"], launched
        server = int((tmp_path / "server").read_text())
        os.killpg(script.pid, signal.SIGTERM)  # what `timeout` does
        script.wait(timeout=40)
        wait_for(lambda: not running(server), 5, "the simulator to be gone")
    finally:
        for pid in (script.pid, server):
            if pid and running(pid):
                os.kill(pid, signal.SIGKILL)
