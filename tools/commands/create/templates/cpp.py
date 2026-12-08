"""A C++ header library with a gtest."""

from .base import Template, write


class CppTemplate(Template):
    summary = "a header library with a gtest"

    def files(self):
        name, folder, suite = self._spec.name, self._spec.folder, self._spec.unit
        write(
            folder / "CMakeLists.txt",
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
            folder / "include" / name / "logic.hpp",
            f"""
#pragma once
namespace {name} {{
inline double scale(double value, double gain) {{ return value * gain; }}
}}  // namespace {name}
""",
        )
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
