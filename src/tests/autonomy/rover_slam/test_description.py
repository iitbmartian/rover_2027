"""The settings file, and which nodes slam.launch.py starts with which settings."""

import os

import pytest
import yaml
from slam_description import SHARE, nodes

pytestmark = pytest.mark.unit

ALWAYS = {"rgbd_sync", "rtabmap", "rtabmap_viz"}
ODOMETRY = {
    "ground_truth": {"gt_odom_tf.py"},
    "ekf": set(),
    "lidar": {"icp_odometry"},
    "visual": {"rgbd_odometry"},
}


def test_rtabmap_settings_are_strings():
    with open(os.path.join(SHARE, "config", "rtabmap.yaml")) as f:
        config = yaml.safe_load(f)
    wrong = [
        (block, name)
        for block, body in config.items()
        if block != "_shared"
        for name, value in body["ros__parameters"].items()
        if "/" in name and not isinstance(value, str)
    ]
    assert wrong == []


@pytest.mark.parametrize("localization", ["false", "true"])
@pytest.mark.parametrize("source", ODOMETRY)
def test_the_odometry_source_and_the_mode_choose_nodes_and_settings(source, localization):
    started = nodes(odom_source=source, localization=localization)
    assert set(started) == ALWAYS | ODOMETRY[source]
    mapper = started["rtabmap"]["params"]
    from_tf = source in ("ground_truth", "ekf")
    for name in ("rtabmap", "rtabmap_viz"):
        assert started[name]["params"].get("odom_frame_id") == ("odom" if from_tf else None)
    assert mapper.get("odom_tf_linear_variance") == (0.01 if source == "ekf" else None)
    assert mapper.get("odom_tf_angular_variance") == (0.005 if source == "ekf" else None)
    mapping = localization == "false"
    assert mapper.get("Mem/IncrementalMemory") == (None if mapping else "false")
    assert mapper.get("Mem/InitWMWithAllNodes") == (None if mapping else "true")
    assert started["rtabmap"]["args"] == (["-d"] if mapping else [])


def test_optional_nodes():
    started = nodes(viz="false", dense_map="true", rviz="true")
    assert set(started) == {"rgbd_sync", "gt_odom_tf.py", "rtabmap", "map_assembler", "rviz2"}
    assembler = started["map_assembler"]
    assert assembler["namespace"] == "dense_map"
    assert assembler["remaps"] == {"mapData": "/mapData"}
    assert started["rviz2"]["args"] == ["-d", os.path.join(SHARE, "rviz", "rover_slam.rviz")]


def test_the_database_is_kept_when_asked():
    assert nodes(delete_db_on_start="false")["rtabmap"]["args"] == []
    path = nodes(database_path="~/maps/a.db")["rtabmap"]["params"]["database_path"]
    assert path == os.path.expanduser("~/maps/a.db")


@pytest.mark.parametrize("value", [True, False])
@pytest.mark.parametrize("source", ["ground_truth", "visual"])
def test_every_node_gets_use_sim_time(source, value):
    started = nodes(
        odom_source=source, use_sim_time=str(value).lower(), dense_map="true", rviz="true"
    )
    assert {n["params"]["use_sim_time"] for n in started.values()} == {value}


def test_the_real_clock_is_the_default():
    # the real rover has no /clock, simulator users pass use_sim_time:=true
    assert {n["params"]["use_sim_time"] for n in nodes(rviz="true").values()} == {False}


def test_the_odometry_estimate_stays_off_the_ground_truth_topic():
    started = nodes(odom_source="lidar")
    assert started["icp_odometry"]["remaps"]["odom"] == "rtabmap/odom"
    assert started["rtabmap"]["remaps"]["odom"] == "rtabmap/odom"


def test_the_rover_box_comes_from_the_description_and_is_the_tuned_one():
    params = nodes()["rtabmap"]["params"]
    box = {name: params[f"Grid/Footprint{name}"] for name in ("Length", "Width", "Height")}
    assert box == {"Length": "1.0", "Width": "0.8", "Height": "0.5"}
