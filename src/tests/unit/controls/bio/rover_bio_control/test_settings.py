"""PackageFiles: every control node has its parameter files and its names."""

from pathlib import Path

import pytest
import yaml
from rover_bio_control.settings import NODES, PackageFiles
from rover_configs import BoardFile, ConfigFiles

pytestmark = pytest.mark.unit

FILES = {
    "box_supervisor": "bio/nodes/box_supervisor.yaml",
    "assay_supervisor": "bio/nodes/assay_supervisor.yaml",
    "assay_model": "bio/nodes/assay_model.yaml",
    "panorama_supervisor": "bio/nodes/panorama_supervisor.yaml",
    "panorama_stitcher": "bio/nodes/panorama_stitcher.yaml",
}


def test_names_yaml_names_the_driver_and_every_control_node():
    with open(PackageFiles().names_path(), encoding="utf-8") as file:
        assert set(yaml.safe_load(file)) == {"biobox_driver", *NODES}


def test_each_node_reads_its_own_file_below_configs():
    for node, name in FILES.items():
        (path,) = PackageFiles().parameters(node)
        assert path == str(ConfigFiles().path(name))
    assert set(FILES) == set(NODES)


def test_the_names_are_read_from_configs_bio():
    assert PackageFiles().names_path() == str(ConfigFiles().path("bio/names.yaml"))


def test_configs_bio_holds_the_board_file_the_names_and_one_file_per_node():
    folder = Path(ConfigFiles().path("bio/names.yaml")).parent
    assert sorted(p.name for p in folder.iterdir()) == ["biobox.yaml", "names.yaml", "nodes"]
    assert sorted(p.name for p in (folder / "nodes").iterdir()) == sorted(
        f"{node}.yaml" for node in ("biobox_driver", *NODES)
    )


def test_the_package_keeps_no_config_folder():
    import rover_bio_control

    package_root = Path(rover_bio_control.__file__).resolve().parents[1]
    assert not (package_root / "config").exists()


def test_every_node_has_its_parameter_file():
    for node in NODES:
        (path,) = PackageFiles().parameters(node)
        with open(path, encoding="utf-8") as file:
            assert node in yaml.safe_load(file), path


def test_an_unknown_node_has_no_files():
    with pytest.raises(KeyError):
        PackageFiles().parameters("biobox_driver")


def node_values(node):
    path = ConfigFiles().path(f"bio/nodes/{node}.yaml")
    return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]


def test_a_box_switch_waits_longer_than_both_driver_connects():
    # biobox_driver connects the feed, then the control socket, each up to its connect_timeout
    driver = node_values("biobox_driver")["connect_timeout"]
    assert node_values("box_supervisor")["connect_timeout"] > 2 * driver


def test_the_waits_for_a_frame_outlast_the_frame_period():
    period = BoardFile.load().require("feed_period")
    # one period, and 2 s for a large frame to cross a weak link
    assert node_values("box_supervisor")["first_frame_timeout"] >= period + 2.0
    # a sample every frame or fewer, so none is counted stale
    assert node_values("assay_supervisor")["sample_period"] >= period
