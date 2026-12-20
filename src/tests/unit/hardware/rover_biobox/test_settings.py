"""PackageFiles and BoardFile: every node has its file and names, the board file is read whole."""

from pathlib import Path

import pytest
import yaml
from rover_biobox.settings import NODES, BoardFile, PackageFiles
from rover_configs import ConfigFiles

pytestmark = pytest.mark.unit


def test_names_yaml_names_exactly_the_six_nodes():
    with open(PackageFiles().names_path(), encoding="utf-8") as file:
        assert set(yaml.safe_load(file)) == set(NODES)


FILES = {
    "biobox_driver": "bio/nodes/biobox_driver.yaml",
    "box_supervisor": "bio/nodes/box_supervisor.yaml",
    "assay_supervisor": "bio/nodes/assay_supervisor.yaml",
    "assay_model": "bio/nodes/assay_model.yaml",
    "panorama_supervisor": "bio/nodes/panorama_supervisor.yaml",
    "panorama_stitcher": "bio/nodes/panorama_stitcher.yaml",
}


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
        f"{node}.yaml" for node in NODES
    )


def test_the_package_keeps_no_config_folder():
    import rover_biobox

    package_root = Path(rover_biobox.__file__).resolve().parents[1]
    assert not (package_root / "config").exists()


def test_every_node_has_its_parameter_file():
    for node in NODES:
        (path,) = PackageFiles().parameters(node)
        with open(path, encoding="utf-8") as file:
            assert node in yaml.safe_load(file), path


def test_an_unknown_node_has_no_files():
    with pytest.raises(KeyError):
        PackageFiles().parameters("wheel")


def test_the_board_file_gives_the_ports_of_the_firmware():
    board = BoardFile.load()
    assert (board.require("feed_port"), board.require("control_port")) == (5000, 5001)


def test_a_missing_board_value_names_the_key(tmp_path):
    path = tmp_path / "biobox.yaml"
    path.write_text("biobox:\n  ros__parameters:\n    feed_port: 5000\n")
    with pytest.raises(ValueError, match="control_port is missing"):
        BoardFile.load(path).require("control_port")


def test_a_file_without_the_block_is_refused(tmp_path):
    path = tmp_path / "biobox.yaml"
    path.write_text("other: {}\n")
    with pytest.raises(ValueError, match="no biobox.ros__parameters"):
        BoardFile.load(path)


def node_values(node):
    (path,) = PackageFiles().parameters(node)
    return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]


def test_a_box_switch_waits_longer_than_both_driver_connects():
    # biobox_driver connects the feed, then the control socket, each up to its connect_timeout
    driver = node_values("biobox_driver")["connect_timeout"]
    assert node_values("box_supervisor")["connect_timeout"] > 2 * driver
