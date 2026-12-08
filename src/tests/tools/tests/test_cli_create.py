"""rover create, run on a throw-away copy of the layout."""

import shutil
from pathlib import Path

import pytest
import test_check

from app.main import App
from commands.create.finish import Formatter

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
CONTAINER_XML = """<package><name>rover_tests</name>
  <!-- One line per package -->
  <test_depend>ament_cmake_gtest</test_depend></package>
"""


@pytest.fixture
def root(tmp_path, monkeypatch):
    runner = tmp_path / "src" / "tests" / "support" / "rover_tests"
    runner.mkdir(parents=True)
    (runner / "package.xml").write_text(CONTAINER_XML)
    (tmp_path / "tools").mkdir()
    shutil.copy(REPO / "tools" / "config.yaml", tmp_path / "tools")
    monkeypatch.setattr(Formatter, "tidy", lambda self, *folders: None)
    return tmp_path


@pytest.fixture
def repo(root):
    def make(kind, name):
        App(root, "posix").run(["create", "controls", name, "--type", kind])
        return root

    return make


def test_a_cpp_suite_is_ignored_by_colcon(repo):
    root = repo("cpp", "demo_cpp")
    assert (root / "src/tests/unit/controls/demo_cpp/CMakeLists.txt").exists()
    assert (root / "src/tests/unit/controls/demo_cpp/COLCON_IGNORE").exists()


def test_an_interface_package_generates_its_messages(repo):
    root = repo("interface", "demo_msgs")
    xml = (root / "src/controls/demo_msgs/package.xml").read_text()
    assert "rosidl_interface_packages" in xml
    assert (root / "src/controls/demo_msgs/msg/Example.msg").exists()


def test_the_python_package_declares_what_it_uses_and_nothing_else(repo):
    root = repo("python", "demo_py")
    xml = (root / "src/controls/demo_py/package.xml").read_text()
    assert "<exec_depend>launch</exec_depend>" in xml
    assert "<exec_depend>launch_ros</exec_depend>" in xml
    assert "<depend>rover_node_kit</depend>" in xml
    assert "rover_msgs" not in xml
    node = (root / "src/controls/demo_py/demo_py/node.py").read_text()
    assert "NodeProcess.run(" in node and "rclpy.spin" not in node


def test_a_library_declares_no_launch_dependency(repo):
    root = repo("library", "demo_lib")
    assert "launch" not in (root / "src/controls/demo_lib/package.xml").read_text()


def test_license_and_maintainer_come_from_config_yaml(root, repo):
    config = root / "tools" / "config.yaml"
    text = config.read_text(encoding="utf-8").replace("license: TODO", "license: Apache-2.0")
    config.write_text(text, encoding="utf-8")
    xml = (repo("library", "demo_lib") / "src/controls/demo_lib/package.xml").read_text()
    assert "<license>Apache-2.0</license>" in xml
    assert 'email="software.mrt.iitb@gmail.com">TBD<' in xml


def test_the_readme_of_a_package_uses_the_rover_command(repo):
    text = (repo("library", "demo_lib") / "src/controls/demo_lib/README.md").read_text()
    assert "rover build demo_lib" in text and "./rover" not in text


def test_the_test_runner_learns_the_package(repo):
    root = repo("library", "demo_lib")
    xml = (root / "src/tests/support/rover_tests/package.xml").read_text()
    assert "<test_depend>demo_lib</test_depend>" in xml


def test_an_existing_package_is_left_alone(repo):
    repo("library", "demo_lib")
    with pytest.raises(SystemExit, match="already has a package.xml"):
        repo("library", "demo_lib")


def test_a_bad_name_is_refused(repo):
    with pytest.raises(SystemExit, match="lowercase"):
        repo("library", "Demo-Lib")


def test_a_dry_run_writes_nothing(root, capsys):
    App(root, "posix").run(["--dry-run", "create", "controls", "demo"])
    assert "would create" in capsys.readouterr().out
    assert not (root / "src" / "controls").exists()


def test_the_python_package_puts_each_test_in_its_layer_and_passes_the_rules(repo):
    root = repo("python", "demo_py")
    tests = root / "src/tests"
    assert (tests / "unit/controls/demo_py/test_logic.py").exists()
    for name in ("test_node.py", "test_contract.py", "test_launch.py"):
        assert (tests / "ros2/controls/demo_py" / name).exists()
    found = [p for p in test_check.problems(root, {}) if "demo_py" in p]
    assert found == []
