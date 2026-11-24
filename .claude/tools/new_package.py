#!/usr/bin/env python3
"""Create a new package from a template, green in CI from the first commit.

usage: new_package.py <group> <name> [--type python|cpp|interface] [--owner NAME] [--desc TEXT]

bringup and biobox are single packages directly under src, so their name is the group name.
"""

import argparse
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
GROUPS = [
    "interfaces",
    "common",
    "electronics",
    "autonomy",
    "comms",
    "sensors",
    "simulation",
    "ui",
    "bridges",
    "bringup",
    "biobox",
]
SINGLE = {"bringup", "biobox"}


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.lstrip("\n"))


def package_xml(name, desc, owner, build_type, deps):
    dep_lines = "\n".join(f"  <depend>{d}</depend>" for d in deps)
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
    test = (
        "  <test_depend>ament_lint_auto</test_depend>\n"
        "  <test_depend>python3-pytest</test_depend>\n"
    )
    btype = "ament_python" if build_type == "ament_python" else "ament_cmake"
    return f"""
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{name}</name>
  <version>0.1.0</version>
  <description>{desc}</description>
  <maintainer email="software.mrt.iitb@gmail.com">{owner}</maintainer>
  <license>TODO</license>
{extra}{dep_lines}
{test}  <export>
    <build_type>{btype}</build_type>
  </export>
</package>
"""


def readme(name, desc):
    return f"""
# {name}

{desc}

```bash
colcon build --packages-select {name}
colcon test --packages-select {name}
```
"""


def contract(name):
    return f"""
package: {name}
status: active
subscribes: []
publishes: []
"""


def make_python(pkg, name):
    write(
        pkg / "setup.py",
        f"""
from setuptools import find_packages, setup

package_name = "{name}"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/{name}.launch.py"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    entry_points={{"console_scripts": ["{name} = {name}.node:main"]}},
)
""",
    )
    write(
        pkg / "setup.cfg",
        f"""
[develop]
script_dir=$base/lib/{name}
[install]
install_scripts=$base/lib/{name}
""",
    )
    write(pkg / "resource" / name, "")
    write(pkg / name / "__init__.py", "")
    write(
        pkg / name / "logic.py",
        '''
"""Pure logic, no rclpy import, so it is unit tested without ROS."""


def scale(value: float, gain: float) -> float:
    return value * gain
''',
    )
    write(
        pkg / name / "node.py",
        f'''
"""Thin ROS wrapper around logic.py."""
import rclpy
from rclpy.node import Node

from {name}.logic import scale


class {"".join(p.title() for p in name.split("_"))}Node(Node):
    def __init__(self):
        super().__init__("{name}")
        self.declare_parameter("gain", 1.0)
        self.get_logger().info(f"started, scale(2)={{scale(2.0, self.get_parameter('gain').value)}}")


def main():
    rclpy.init()
    node = {"".join(p.title() for p in name.split("_"))}Node()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
''',
    )
    write(
        pkg / "test" / "test_logic.py",
        f"""
from {name}.logic import scale


def test_scale():
    assert scale(2.0, 3.0) == 6.0
""",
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


def make_cpp(pkg, name):
    write(
        pkg / "CMakeLists.txt",
        f"""
cmake_minimum_required(VERSION 3.8)
project({name})
find_package(ament_cmake REQUIRED)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_logic test/test_logic.cpp)
  target_include_directories(test_logic PRIVATE include)
endif()
install(DIRECTORY include/ DESTINATION include)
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
    write(
        pkg / "test" / "test_logic.cpp",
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("group", choices=GROUPS)
    ap.add_argument("name")
    ap.add_argument("--type", choices=["python", "cpp", "interface"], default="python")
    ap.add_argument("--owner", default="TBD")
    ap.add_argument("--desc", default="TODO: one line scope")
    a = ap.parse_args()
    if a.group in SINGLE and a.name != a.group:
        sys.exit(f"{a.group} is a single package, use the name {a.group}")
    pkg = REPO / "src" / a.group if a.group in SINGLE else REPO / "src" / a.group / a.name
    if pkg.exists() and (pkg / "package.xml").exists():
        sys.exit(f"{pkg} already has a package.xml")
    for stale in ("COLCON_IGNORE",):
        if (pkg / stale).exists():
            (pkg / stale).unlink()
    base_deps = (
        [] if a.type == "interface" else (["rclpy", "rover_msgs"] if a.type == "python" else [])
    )
    if a.group == "interfaces" or a.name == "rover_msgs":
        base_deps = [d for d in base_deps if d != "rover_msgs"]
    btype = {"python": "ament_python", "cpp": "ament_cmake", "interface": "interface"}[a.type]
    write(pkg / "package.xml", package_xml(a.name, a.desc, a.owner, btype, base_deps))
    write(pkg / "README.md", readme(a.name, a.desc))
    if a.type != "interface":
        write(pkg / "contract.yaml", contract(a.name))
    {"python": make_python, "cpp": make_cpp, "interface": make_interface}[a.type](pkg, a.name)
    print(f"created {pkg.relative_to(REPO)}")


if __name__ == "__main__":
    main()
