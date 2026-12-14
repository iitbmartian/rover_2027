cmake_minimum_required(VERSION 3.8)
project(mrt_arm_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/differential_wrist_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
