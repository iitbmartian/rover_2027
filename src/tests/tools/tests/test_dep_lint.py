import dep_lint
import pytest
from tree import package, write

pytestmark = pytest.mark.unit


def problems(tmp_path, files, allow=None, deps=()):
    base = {
        "src/controls/demo/package.xml": package("demo", *deps),
        "src/interfaces/base/package.xml": package("base"),
        "src/autonomy/other/package.xml": package("other"),
        "src/tests/support/rover_tests/package.xml": package("rover_tests"),
    }
    return "\n".join(dep_lint.problems(write(tmp_path, {**base, **files}), allow or {}))


def test_an_undeclared_python_import_fails(tmp_path):
    files = {"src/controls/demo/demo/node.py": "import os\nimport yaml\nfrom tf2_ros import X\n"}
    found = problems(tmp_path, files)
    assert "demo uses yaml" in found and "demo uses tf2_ros" in found
    assert "uses os" not in found


def test_declared_aliases_and_own_modules_pass(tmp_path):
    files = {
        "src/controls/demo/demo/__init__.py": "",
        "src/controls/demo/demo/node.py": "import yaml\nfrom demo import x\nimport tf2_ros\n",
    }
    assert problems(tmp_path, files, deps=("python3-yaml", "tf2_ros_py")) == ""


def test_a_cpp_include_and_find_package_need_the_manifest(tmp_path):
    files = {
        "src/controls/demo/src/a.cpp": '#include <sys/socket.h>\n#include "rclcpp/rclcpp.hpp"\n',
        "src/controls/demo/CMakeLists.txt": "find_package(ament_cmake REQUIRED)\n"
        "find_package(tf2 REQUIRED)\n",
    }
    found = problems(tmp_path, files)
    assert "demo uses rclcpp" in found and "demo uses tf2" in found
    assert "uses sys" not in found


def test_a_cross_group_launch_reference_fails_even_when_declared(tmp_path):
    files = {"src/controls/demo/launch/a.launch.py": 'Node(package="other", executable="x")\n'}
    assert "demo uses other" in problems(tmp_path, files)
    assert "depends on other (autonomy)" in problems(tmp_path, files, deps=("other",))


def test_a_test_import_needs_the_runner_or_the_tested_manifest(tmp_path):
    files = {"src/tests/unit/controls/demo/test_a.py": "import numpy\nimport demo\n"}
    assert "tests of demo uses numpy" in problems(tmp_path, files)


def test_allowed_findings_pass_and_stale_entries_fail(tmp_path):
    files = {"src/controls/demo/demo/node.py": "import yaml\n"}
    assert problems(tmp_path, files, {"undeclared": {"demo": ["yaml"]}}) == ""
    stale = {"undeclared": {"demo": ["yaml", "numpy"]}}
    assert "no longer needed" in problems(tmp_path, files, stale)


def test_a_package_name_handed_to_a_launch_helper_counts(tmp_path):
    files = {"src/controls/demo/launch/a.launch.py": 'start("other", "x")\n'}
    assert "demo uses other" in problems(tmp_path, files)
