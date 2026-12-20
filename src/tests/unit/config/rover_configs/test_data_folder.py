"""rover_configs reads configs/ from the checkout and from an installed share folder, and the
folders it replaced are gone from every tracked file."""

import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigLoader  # noqa: E402
from rover_configs.loader import SOURCE_ROOT  # noqa: E402

pytestmark = pytest.mark.unit

OLD_PATHS = tuple(
    re.compile(p)
    for p in (
        r"src/hardware/drive",
        r"src/hardware/bus",
        r"hardware/drive/rover_",
        r"hardware/bus/rover_can_bus",
        r"rover_wheel_boards",
        r"unit/configs/",
        r"(?<![\w])configs/rover_configs",
        r"(?<![\w])configs/package\.xml",
    )
)


def test_the_checkout_default_is_the_configs_folder_of_the_repository():
    assert SOURCE_ROOT == REPO / "configs"
    assert (SOURCE_ROOT / "can" / "buses.yaml").is_file()


def test_the_loader_reads_the_checkout_when_nothing_is_installed(monkeypatch):
    for name in ("ament_index_python", "ament_index_python.packages"):
        monkeypatch.setitem(sys.modules, name, None)  # also when ROS has loaded them already
    assert ConfigLoader().root == SOURCE_ROOT


def test_the_loader_reads_an_installed_share_folder(tmp_path, monkeypatch):
    share = tmp_path / "share" / "rover_configs"
    for part in ("can", "arm"):  # what the package build installs from configs/
        shutil.copytree(SOURCE_ROOT / part, share / part)
    packages = type(sys)("ament_index_python.packages")
    packages.get_package_share_directory = lambda name: str(share)
    monkeypatch.setitem(sys.modules, "ament_index_python", type(sys)("ament_index_python"))
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)
    loader = ConfigLoader()
    assert loader.root == share
    assert loader.load().can_id("fl", "motors") == ConfigLoader(SOURCE_ROOT).load().can_id(
        "fl", "motors"
    )


def test_the_cmake_installs_the_data_from_the_root_folder():
    cmake = (REPO / "src/config/rover_configs/CMakeLists.txt").read_text(encoding="utf-8")
    assert "../../../configs" in cmake and "install(DIRECTORY ${CONFIGS_DATA}/can" in cmake


# Folders the laptop tools (`rover up`, `rover status`, `rover panel`) read from the checkout.
READ_FROM_THE_CHECKOUT = {"stack"}


def test_every_folder_of_configs_with_yaml_is_installed():
    cmake = (REPO / "src/config/rover_configs/CMakeLists.txt").read_text(encoding="utf-8")
    installed = set(re.findall(r"\$\{CONFIGS_DATA\}/(\w+)", cmake))
    folders = [p for p in (REPO / "configs").iterdir() if p.is_dir()]
    with_yaml = {p.name for p in folders if any(p.rglob("*.yaml"))}
    assert with_yaml - installed - READ_FROM_THE_CHECKOUT == set()


def test_no_tracked_file_names_a_folder_that_was_moved():
    listed = subprocess.run(
        ["git", "-C", str(REPO), "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        capture_output=True,
        check=True,
    ).stdout.decode()
    here = Path(__file__).relative_to(REPO).as_posix()
    found = []
    for name in filter(None, listed.split("\0")):
        path = REPO / name
        if name == here or name.startswith("docs/test-reports/") or not path.is_file():
            continue
        if name.startswith("docs/plans/") or path.suffix in {".svg", ".png", ".pyc", ".jpg"}:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        found += [f"{name}: {old.pattern}" for old in OLD_PATHS if old.search(text)]
    assert found == []
