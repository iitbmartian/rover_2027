"""Both costmaps of both files keep the red no-go zones of rover_perception's red_zone node."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_nav2"))
PERCEPTION = Path(get_package_share_directory("rover_perception"))
PARAMS = ["nav2_params.yaml", "nav2_params_sim.yaml"]
COSTMAPS = ["local_costmap", "global_costmap"]


def costmap(name, which):
    params = yaml.safe_load((SHARE / "config" / name).read_text())
    return params[which][which]["ros__parameters"]


@pytest.mark.parametrize("which", COSTMAPS)
@pytest.mark.parametrize("name", PARAMS)
def test_the_red_zone_layer_comes_before_the_inflation(name, which):
    plugins = costmap(name, which)["plugins"]
    assert "red_zone_layer" in plugins
    assert plugins.index("red_zone_layer") < plugins.index("inflation_layer")


@pytest.mark.parametrize("which", COSTMAPS)
@pytest.mark.parametrize("name", PARAMS)
def test_the_red_zone_layer_marks_ground_zones_and_never_clears_them(name, which):
    layer = costmap(name, which)["red_zone_layer"]
    assert layer["plugin"] == "nav2_costmap_2d::ObstacleLayer"
    assert layer["enabled"] is True
    assert layer["observation_sources"].split() == ["red_zone"]
    source = layer["red_zone"]
    assert (source["marking"], source["clearing"]) == (True, False)
    # a painted zone lies on the ground: heights are above the ground in the costmap frame
    assert source["min_obstacle_height"] < 0.0 < source["max_obstacle_height"]
    # a silent detector must not stop navigation
    assert source["expected_update_rate"] == 0.0


@pytest.mark.parametrize("which", COSTMAPS)
@pytest.mark.parametrize("name", PARAMS)
def test_the_layer_reads_the_topic_the_detector_publishes(name, which):
    names = yaml.safe_load((PERCEPTION / "config" / "names.yaml").read_text())["red_zone"]
    source = costmap(name, which)["red_zone_layer"]["red_zone"]
    assert source["topic"] == "/" + names["zone_points"]
    assert source["data_type"] == "PointCloud2"


@pytest.mark.parametrize("which", COSTMAPS)
@pytest.mark.parametrize("name", PARAMS)
def test_the_layer_reaches_no_farther_than_the_detector_trusts_depth(name, which):
    detector = yaml.safe_load((PERCEPTION / "config" / "red_zone.yaml").read_text())
    max_depth = detector["red_zone"]["ros__parameters"]["points"]["max_depth"]
    assert costmap(name, which)["red_zone_layer"]["red_zone"]["obstacle_max_range"] <= max_depth
