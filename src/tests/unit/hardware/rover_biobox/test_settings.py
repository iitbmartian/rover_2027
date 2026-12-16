"""PackageFiles and BoardFile: every node has its file and names, the board file is read whole."""

from pathlib import Path

import pytest
import yaml
from rover_biobox.settings import NODES, BoardFile, PackageFiles

pytestmark = pytest.mark.unit


def test_names_yaml_names_exactly_the_six_nodes():
    with open(PackageFiles().names_path(), encoding="utf-8") as file:
        assert set(yaml.safe_load(file)) == set(NODES)


FILES = {
    "biobox_driver": "config/boxes/biobox_driver.yaml",
    "box_supervisor": "config/boxes/box_supervisor.yaml",
    "assay_supervisor": "config/assay/assay_supervisor.yaml",
    "assay_model": "config/assay/assay_model.yaml",
    "panorama_supervisor": "config/panorama/panorama_supervisor.yaml",
    "panorama_stitcher": "config/panorama/panorama_stitcher.yaml",
}


def test_each_node_reads_its_own_file():
    for node, name in FILES.items():
        (path,) = PackageFiles().parameters(node)
        assert path.endswith(name)
    assert set(FILES) == set(NODES)


def test_config_holds_only_the_names_and_one_folder_per_feature():
    config = Path(PackageFiles().names_path()).parent
    assert sorted(p.name for p in config.iterdir()) == ["assay", "boxes", "names.yaml", "panorama"]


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
