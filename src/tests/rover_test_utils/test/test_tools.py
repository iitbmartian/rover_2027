"""The generator and the suite check in .claude/tools, run on a throw-away copy of the layout."""

import importlib.util
import sys
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

TOOLS = next(p / ".claude" / "tools" for p in Path(__file__).parents if (p / ".claude").is_dir())
CONTAINER_XML = """<package><name>rover_tests</name>
  <!-- One line per package -->
  <test_depend>ament_cmake_gtest</test_depend></package>
"""


def load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def repo(tmp_path, monkeypatch):
    (tmp_path / "src" / "tests" / "rover_tests").mkdir(parents=True)
    (tmp_path / "src" / "tests" / "rover_tests" / "package.xml").write_text(CONTAINER_XML)
    module = load("new_package")
    tests = tmp_path / "src" / "tests"
    for key, value in {
        "REPO": tmp_path,
        "TESTS": tests,
        "CONTAINER": tests / "rover_tests",
    }.items():
        monkeypatch.setattr(module, key, value)
    monkeypatch.setattr(module, "tidy", lambda *folders: None)

    def make(kind, name):
        monkeypatch.setattr(sys, "argv", ["new_package.py", "controls", name, "--type", kind])
        module.main()
        return tmp_path

    return make


def test_a_cpp_suite_is_ignored_by_colcon(repo):
    root = repo("cpp", "demo_cpp")
    assert (root / "src/tests/controls/demo_cpp/CMakeLists.txt").exists()
    assert (root / "src/tests/controls/demo_cpp/COLCON_IGNORE").exists()


def test_the_python_package_declares_what_it_uses_and_nothing_else(repo):
    root = repo("python", "demo_py")
    xml = (root / "src/controls/demo_py/package.xml").read_text()
    assert "<exec_depend>launch</exec_depend>" in xml
    assert "<exec_depend>launch_ros</exec_depend>" in xml
    assert "<depend>rover_ros_utils</depend>" in xml
    assert "rover_msgs" not in xml
    node = (root / "src/controls/demo_py/demo_py/node.py").read_text()
    assert "run_node(" in node and "rclpy.spin" not in node


def test_a_library_declares_no_launch_dependency(repo):
    root = repo("library", "demo_lib")
    assert "launch" not in (root / "src/controls/demo_lib/package.xml").read_text()


def test_license_and_maintainer_are_written_from_one_place():
    module = load("new_package")
    module.LICENSE = "Apache-2.0"
    xml = module.package_xml("demo", "d", "Someone", "ament_python", [])
    assert "<license>Apache-2.0</license>" in xml
    xml = load("new_package").package_xml("demo", "d", "Someone", "ament_python", [])
    assert "<license>TODO</license>" in xml
    assert "software.mrt.iitb@gmail.com" in xml


def test_the_suite_check_requires_colcon_ignore(tmp_path, monkeypatch):
    check = load("test_check")
    suite = tmp_path / "controls" / "demo"
    suite.mkdir(parents=True)
    (suite / "CMakeLists.txt").write_text("")
    monkeypatch.setattr(check, "REPO", tmp_path)
    monkeypatch.setattr(check, "TESTS", tmp_path)
    assert "no COLCON_IGNORE" in "".join(check.colcon_ignore_problems())
    (suite / "COLCON_IGNORE").write_text("")
    assert check.colcon_ignore_problems() == []


def test_the_contract_check_reads_services_and_actions(tmp_path, monkeypatch):
    check = load("contract_check")
    folder = tmp_path / "src" / "g" / "demo"
    folder.mkdir(parents=True)
    (folder / "package.xml").write_text("")
    monkeypatch.setattr(check, "REPO", tmp_path)
    file = folder / "contract.yaml"
    file.write_text(
        "package: demo\nstatus: active\nservices:\n  - {name: arm}\n"
        "actions:\n  - {name: /go, type: a/action/Go}\n"
    )
    errors = " ".join(check.check(file))
    assert "services entries need name and type" in errors
    assert "relative action name" in errors
    file.write_text(
        "package: demo\nstatus: active\nservices:\n  - {name: arm, type: std_srvs/srv/SetBool}\n"
    )
    assert check.check(file) == []
