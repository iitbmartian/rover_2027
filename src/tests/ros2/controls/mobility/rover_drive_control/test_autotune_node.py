"""The auto tuner: its file, its refusals, and a whole run on the mock through wheel_controller."""

import json
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.tuning.autotune_node import AutotuneNode
from rover_drive_joints.joint_names import JOINTS
from rover_fakes.mock.mock_adapter_node import MockAdapterNode
from rover_msgs.msg import AutotuneStatus
from rover_test_utils import Probe, file_overrides, wait_for
from std_srvs.srv import SetBool

pytestmark = pytest.mark.ros


def build(cls, name, **params):
    overrides = [Parameter(k.replace("__", "."), value=v) for k, v in params.items()]
    return cls(cli_args=PackageFiles().cli_args(name), parameter_overrides=overrides)


@pytest.mark.parametrize(
    "params, match",
    [
        (dict(loops=["drive", "arm"]), "loops"),
        (dict(update_rate=0.0), "update_rate"),
        (dict(wheels=["fr", "xx"]), "wheels"),
        (dict(wheels=["fr", "fr"]), "wheels"),
        (dict(steer__gate__ladder="sideways"), "ladder"),
        (dict(drive__gate__ti_rules=["fast"]), "ti_rules"),
    ],
)
def test_settings_it_cannot_run_with_stop_it_by_name(ros, params, match):
    with pytest.raises(ValueError, match=match):
        build(AutotuneNode, "autotune", **params)


def test_without_a_running_drive_it_aborts_after_the_wait_and_writes_its_report(ros, tmp_path):
    tuner = build(AutotuneNode, "autotune", wait_timeout=0.5, output_dir=str(tmp_path))
    with ros.running(tuner):
        wait_for(lambda: tuner.code is not None, 10, "the tuner to give up")
    assert tuner.code == 1
    report = json.loads(next(tmp_path.glob("*.json")).read_text())
    assert report["summary"].startswith("aborted: no feedback or drive not running")


def test_an_abort_asks_the_brake_node_for_the_brake(ros, tmp_path):
    asked = []

    def serve(request, response):
        asked.append(request.data)
        response.success = True
        return response

    tuner = build(AutotuneNode, "autotune", wait_timeout=0.5, output_dir=str(tmp_path))
    watcher = Probe("watcher")
    watcher.create_service(SetBool, "safety/brake_request", serve)
    with ros.running(watcher, tuner):
        wait_for(lambda: tuner.code is not None, 10, "the tuner to give up")
        wait_for(lambda: asked, 5, "the brake request")
    assert asked[0] is True


def test_a_run_on_one_wheel_needs_and_moves_only_that_wheel(ros, tmp_path):
    settings = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"
    mock = MockAdapterNode(parameter_overrides=file_overrides("mock_adapter", settings))
    controller = build(WheelControllerNode, "wheel_controller", gain_changes=True)
    tuner = build(AutotuneNode, "autotune", output_dir=str(tmp_path), domain="one", wheels=["br"])
    with ros.running(mock, controller, tuner):
        wait_for(lambda: tuner.code is not None, 150, "the tuning run to end")
    assert tuner.code == 0, tuner.run.events[-3:]
    report = json.loads(next(tmp_path.glob("autotune_one_*.json")).read_text())
    assert set(report["joints"]) == {"br_drive", "br_steer"}


def test_a_whole_run_on_the_mock_tunes_verifies_and_leaves_gains_it_can_stand_behind(ros, tmp_path):
    settings = Path(get_package_share_directory("rover_fakes")) / "config" / "mock_drive.yaml"
    mock = MockAdapterNode(parameter_overrides=file_overrides("mock_adapter", settings))
    controller = build(WheelControllerNode, "wheel_controller", gain_changes=True)
    tuner = build(AutotuneNode, "autotune", output_dir=str(tmp_path), domain="mock")
    watcher = Probe("watcher")
    watcher.listen("mobility/autotune/status", AutotuneStatus)
    before = {j: controller.ctl.gains(j) for j in JOINTS}
    with ros.running(watcher, mock, controller, tuner):
        wait_for(lambda: tuner.code is not None, 150, "the tuning run to end")
        lines = watcher.messages("mobility/autotune/status")
    assert tuner.code == 0, tuner.run.events[-3:]
    phases = {m.phase for m in lines}
    assert {AutotuneStatus.PRECHECK, AutotuneStatus.EXCITE, AutotuneStatus.FIT} <= phases
    report = json.loads(next(tmp_path.glob("autotune_mock_*.json")).read_text())
    assert report["domain"] == "mock" and set(report["joints"]) == set(JOINTS)
    for j in JOINTS:  # what stays is either the tuned and verified gains or the ones before
        now = controller.ctl.gains(j)
        kept = tuner.run.applied.get(j)
        expected = before[j] if kept is None else kept
        assert now.kp == pytest.approx(expected.kp) and now.ki == pytest.approx(expected.ki)
