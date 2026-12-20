"""The whole stack in headless Gazebo drives to a goal and its estimate follows the truth."""

import json
import os
import signal
import subprocess
from pathlib import Path

import pytest
from rover_test_utils import NodeProcess

pytestmark = pytest.mark.sim

# the simulator, the brake, the drive stack, the filter, SLAM and navigation
STACK = Path(__file__).with_name("sim_stack.launch.py")

# the old implementation reached 0.11 to 0.12 m from the goal with at most 0.019 m of filter error
GOAL_ERROR = 0.2  # m
FILTER_ERROR = 0.05  # m


@pytest.mark.limit(600)
def test_the_stack_reaches_a_goal(tmp_path):
    env = {"GZ_PARTITION": f"rover_auto_{os.getpid()}"}
    launch = [
        "ros2", "launch", str(STACK), "autonomy:=true", f"database_path:={tmp_path / 'slam.db'}",
    ]  # fmt: skip
    result = tmp_path / "result.json"
    with NodeProcess(launch, env=env) as stack:
        check = subprocess.run(
            ["ros2", "run", "rover_tests", "autonomy_check.py", "--output", str(result)],
            capture_output=True,
            text=True,
            timeout=500,
        )
        stack.stop(signal.SIGINT, timeout=40)
    assert result.exists(), check.stderr[-3000:] + stack.output()[-3000:]
    summary = json.loads(result.read_text())
    failed = {k: v["detail"] for k, v in summary["checks"].items() if not v["passed"]}
    assert not failed, failed
    assert summary["goal"]["final_distance_truth_m"] < GOAL_ERROR
    assert summary["ekf_error"]["max_m"] < FILTER_ERROR
    assert summary["cmd_vel_publishers"] == ["collision_monitor"]
