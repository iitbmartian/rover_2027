#!/usr/bin/env python3
"""Create a new package from a template, green in CI from the first commit.

usage: tools/new_package.py <group> <name> [--type python|cpp|interface|library] [--owner NAME] [--desc TEXT]

python    a node, a launch file and a contract.yaml
library   plain Python code with no node
cpp       a header library with a gtest
interface messages

The tests of the package go to src/tests/<layer>/<group>/<name>, where
src/tests/tools/lint/test_check.py looks for them, and the package is added to the test_depend lines of rover_tests/package.xml.
"""

import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
TESTS = REPO / "src" / "tests"
CONTAINER = TESTS / "support" / "rover_tests"
# set in main: src/tests/unit/<group>/<name> and src/tests/ros2/<group>/<name>
UNIT = ROS2 = None
# The one place a new package gets its licence and maintainer from. Set LICENSE once the project
# has chosen one, and every package made after that carries it. TODO is kept until then.
LICENSE = "TODO"
MAINTAINER = "TBD"
MAINTAINER_EMAIL = "software.mrt.iitb@gmail.com"
DESCRIPTION = "TODO: one line scope"
GROUPS = ["interfaces", "autonomy", "simulation", "hardware", "controls", "bringup"]


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.lstrip("\n"))


def class_name(name):
    return "".join(part.title() for part in name.split("_")) + "Node"


def package_xml(name, desc, owner, build_type, deps, exec_deps=()):
    dep_lines = "\n".join(f"  <depend>{d}</depend>" for d in deps)
    dep_lines += "".join(f"\n  <exec_depend>{d}</exec_depend>" for d in exec_deps)
    extra = ""
    if build_type == "ament_cmake":
        extra = "  <buildtool_depend>ament_cmake</buildtool_depend>\n"
    elif build_type == "interface":
        extra = (
            "  <buildtool_depend>ament_cmake</buildtool_depend>\n"
            "  <buildtool_depend>rosidl_default_generators</buildtool_depend>\n"
            "  <exec_depend>rosidl_default_runtime</exec_depend>\n"
            "  <member_of_group>rosidl_interface_packages</member_of_group>\n"
        )
    btype = "ament_python" if build_type == "ament_python" else "ament_cmake"
    return f"""
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{name}</name>
  <version>0.1.0</version>
  <description>{desc}</description>
  <maintainer email="{MAINTAINER_EMAIL}">{owner}</maintainer>
  <license>{LICENSE}</license>
{extra}{dep_lines}
  <export>
    <build_type>{btype}</build_type>
  </export>
</package>
"""


def readme(name, desc):
    return f"""
# {name}

{desc}

## Run

```bash
./rover build {name}
./rover test {name}
```

## Interfaces

Topics are listed in `contract.yaml`. Delete this section if there is none.

## Parameters

Name, default, unit and meaning of what an operator may change. Delete if none.
"""


def contract(name):
    return f"""
package: {name}
status: active
subscribes: []
publishes: []
"""


def register_suite(name):
    """Add the package to the test_depend lines of rover_tests, which keep the packages sorted."""
    xml = CONTAINER / "package.xml"
    lines = xml.read_text().splitlines()
    start = next(i for i, line in enumerate(lines) if "<!-- One line per package" in line) + 1
    end = next(i for i, line in enumerate(lines) if "ament_cmake_gtest" in line)
    entry = f"  <test_depend>{name}</test_depend>"
    block = sorted(set(lines[start:end]) | {entry})
    xml.write_text("\n".join(lines[:start] + block + lines[end:]) + "\n")


def setup_py(name, with_node):
    share = '"package.xml", "contract.yaml"' if with_node else '"package.xml"'
    launch = (
        f'        ("share/" + package_name + "/launch", ["launch/{name}.launch.py"]),\n'
        if with_node
        else ""
    )
    entry = (
        f'    entry_points={{"console_scripts": ["{name} = {name}.node:main"]}},\n'
        if with_node
        else ""
    )
    return f"""
from setuptools import find_packages, setup

package_name = "{name}"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, [{share}]),
{launch}    ],
    install_requires=["setuptools"],
    zip_safe=True,
{entry})
"""


def python_scaffold(pkg, name, with_node):
    write(pkg / "setup.py", setup_py(name, with_node))
    write(
        pkg / "setup.cfg",
        f"[develop]\nscript_dir=$base/lib/{name}\n[install]\ninstall_scripts=$base/lib/{name}\n",
    )
    write(pkg / "resource" / name, "")
    write(pkg / name / "__init__.py", "")
    write(
        pkg / name / "logic.py",
        '''
"""Pure logic with no rclpy import, so it is unit tested without ROS."""


def scale(value: float, gain: float) -> float:
    return value * gain
''',
    )
    write(
        UNIT / "test_logic.py",
        f"""
import pytest

from {name}.logic import scale

pytestmark = pytest.mark.unit


def test_scale():
    assert scale(2.0, 3.0) == 6.0
""",
    )


def make_library(pkg, name):
    python_scaffold(pkg, name, with_node=False)


def make_python(pkg, name):
    python_scaffold(pkg, name, with_node=True)
    cls = class_name(name)
    suite = ROS2
    write(
        pkg / name / "node.py",
        f'''
"""Thin ROS wrapper around logic.py."""

from rclpy.node import Node
from rover_ros_utils.runner import run_node

from {name}.logic import scale


class {cls}(Node):
    def __init__(self):
        super().__init__("{name}")
        self.declare_parameter("gain", 1.0)
        self.get_logger().info(f"started, scale(2)={{scale(2.0, self.get_parameter('gain').value)}}")


def main():
    run_node({cls})  # stops cleanly on SIGINT and SIGTERM
''',
    )
    write(
        pkg / "launch" / f"{name}.launch.py",
        f"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package="{name}", executable="{name}")])
""",
    )
    write(
        suite / "test_node.py",
        f"""
import pytest

from {name}.node import {cls}

pytestmark = pytest.mark.ros


def test_the_node_starts_with_its_default_parameters(ros):
    node = {cls}()
    try:
        assert node.get_parameter("gain").value == 1.0
    finally:
        node.destroy_node()
""",
    )
    write(
        suite / "test_contract.py",
        f"""
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

from {name}.node import {cls}
from rover_test_utils import Probe, contract_problems, load_contract

CONTRACT = load_contract(Path(get_package_share_directory("{name}")) / "contract.yaml")
pytestmark = pytest.mark.ros


def test_the_node_matches_its_contract(ros):
    watcher, node = Probe("contract_watcher"), {cls}()
    with ros.running(watcher, node):
        assert contract_problems(watcher, CONTRACT, [node.get_name()], timeout=5) == []
""",
    )
    write(
        suite / "test_launch.py",
        f"""
# Starts the node from its launch file, then stops it and checks that it left cleanly.
import unittest
from pathlib import Path

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from ament_index_python.packages import get_package_share_directory

from rover_test_utils import isolate_domain

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    path = Path(get_package_share_directory("{name}")) / "launch" / "{name}.launch.py"
    source = launch.launch_description_sources.PythonLaunchDescriptionSource(str(path))
    included = launch.actions.IncludeLaunchDescription(source)
    return launch.LaunchDescription([included, launch_testing.actions.ReadyToTest()])


class TestStarts(unittest.TestCase):
    def test_the_node_reports_that_it_started(self, proc_output):
        proc_output.assertWaitFor("started", timeout=20)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
""",
    )


def make_cpp(pkg, name):
    write(
        pkg / "CMakeLists.txt",
        f"""
cmake_minimum_required(VERSION 3.8)
project({name})
find_package(ament_cmake REQUIRED)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_package()
""",
    )
    write(
        pkg / "include" / name / "logic.hpp",
        f"""
#pragma once
namespace {name} {{
inline double scale(double value, double gain) {{ return value * gain; }}
}}  // namespace {name}
""",
    )
    suite = UNIT
    # colcon would take the suite's CMakeLists.txt for a second package of the same name
    write(suite / "COLCON_IGNORE", "")
    write(
        suite / "CMakeLists.txt",
        f"""
find_package({name} REQUIRED)
ament_add_ros_isolated_gtest({name}_test_logic test_logic.cpp)
ament_target_dependencies({name}_test_logic {name})
""",
    )
    write(
        suite / "test_logic.cpp",
        f"""
#include <gtest/gtest.h>
#include "{name}/logic.hpp"
TEST(Logic, Scale) {{ EXPECT_DOUBLE_EQ({name}::scale(2.0, 3.0), 6.0); }}
""",
    )


def make_interface(pkg, name):
    write(
        pkg / "CMakeLists.txt",
        f"""
cmake_minimum_required(VERSION 3.8)
project({name})
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# One message per file, kept sorted, so two people adding messages do not conflict.
file(GLOB MSG_FILES CONFIGURE_DEPENDS RELATIVE ${{CMAKE_CURRENT_SOURCE_DIR}} msg/*.msg)
file(GLOB SRV_FILES CONFIGURE_DEPENDS RELATIVE ${{CMAKE_CURRENT_SOURCE_DIR}} srv/*.srv)
file(GLOB ACTION_FILES CONFIGURE_DEPENDS RELATIVE ${{CMAKE_CURRENT_SOURCE_DIR}} action/*.action)
rosidl_generate_interfaces(${{PROJECT_NAME}} ${{MSG_FILES}} ${{SRV_FILES}} ${{ACTION_FILES}})
ament_package()
""",
    )
    write(
        pkg / "msg" / "Example.msg",
        "# Replace with a real message. Messages that use other packages need DEPENDENCIES in CMakeLists.\nfloat64 value\n",
    )
    write(
        UNIT / "test_messages.py",
        f"""
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from {name}.msg import Example

pytestmark = pytest.mark.unit


def test_default_message_is_zero():
    assert Example().value == 0.0


def test_round_trip_keeps_values():
    sent = Example(value=0.25)
    assert deserialize_message(serialize_message(sent), Example).value == 0.25
""",
    )


def tidy(*folders):
    """Sort imports and format like pre-commit does, so the new files are clean from the start."""
    ruff = shutil.which("ruff")
    if ruff is None:
        print("ruff not found, run: pre-commit run --all-files")
        return
    paths = [str(f) for f in folders]
    subprocess.run([ruff, "check", "--fix", "--quiet", "--select", "I,F", *paths], cwd=REPO)
    subprocess.run([ruff, "format", "--quiet", *paths], cwd=REPO)


MAKERS = {
    "python": make_python,
    "library": make_library,
    "cpp": make_cpp,
    "interface": make_interface,
}
BUILD_TYPES = {
    "python": "ament_python",
    "library": "ament_python",
    "cpp": "ament_cmake",
    "interface": "interface",
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("group", choices=GROUPS)
    ap.add_argument("name")
    ap.add_argument("--type", choices=sorted(MAKERS), default="python")
    ap.add_argument("--owner", default=MAINTAINER)
    ap.add_argument("--desc", default=DESCRIPTION)
    a = ap.parse_args()
    if not re.fullmatch(r"[a-z][a-z0-9_]*", a.name):
        sys.exit("a package name uses lowercase letters, digits and underscores")
    pkg = REPO / "src" / a.group / a.name
    if pkg.exists() and (pkg / "package.xml").exists():
        sys.exit(f"{pkg} already has a package.xml")
    if (pkg / "COLCON_IGNORE").exists():
        (pkg / "COLCON_IGNORE").unlink()
    global UNIT, ROS2
    UNIT = TESTS / "unit" / a.group / a.name
    ROS2 = TESTS / "ros2" / a.group / a.name
    # only what the template imports or launches: rclpy and run_node, and launch for its launch file
    deps = ["rclpy", "rover_ros_utils"] if a.type == "python" else []
    exec_deps = ["launch", "launch_ros"] if a.type == "python" else []
    write(
        pkg / "package.xml",
        package_xml(a.name, a.desc, a.owner, BUILD_TYPES[a.type], deps, exec_deps),
    )
    write(pkg / "README.md", readme(a.name, a.desc))
    if a.type == "python":
        write(pkg / "contract.yaml", contract(a.name))
    MAKERS[a.type](pkg, a.name)
    register_suite(a.name)
    suites = [folder for folder in (UNIT, ROS2) if folder.is_dir()]
    tidy(pkg, *suites)
    made = ", ".join(str(f.relative_to(REPO)) for f in suites)
    print(f"created {pkg.relative_to(REPO)}, tests in {made}")


if __name__ == "__main__":
    main()
