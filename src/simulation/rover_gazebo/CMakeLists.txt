cmake_minimum_required(VERSION 3.8)
project(rover_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# Entry points, one thin script per node, named as the launch files expect them.
install(PROGRAMS
  scripts/rover_kinematics_node.py
  scripts/rocker_coupling_node.py
  scripts/rocker_hold_node.py
  scripts/control_node.py
  scripts/teleop_rover.py
  scripts/teleop_rover_gui.py
  scripts/measure_rover.py
  scripts/stability_test.py
  tools/run_stability_suite.sh
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config worlds models docs DESTINATION share/${PROJECT_NAME})

# The marsyard world and its texture are generated, seeded, so every build gives the same yard.
set(GENERATED ${CMAKE_CURRENT_BINARY_DIR}/generated)
set(MARSYARD_WORLD ${GENERATED}/worlds/marsyard.sdf)
set(MARSYARD_TEXTURE ${GENERATED}/models/MarsyardGround/materials/textures/regolith.png)
add_custom_command(
  OUTPUT ${MARSYARD_WORLD} ${MARSYARD_TEXTURE}
  COMMAND ${CMAKE_COMMAND} -E env python3 ${CMAKE_CURRENT_SOURCE_DIR}/tools/make_marsyard.py
          --out ${GENERATED}
  DEPENDS tools/make_marsyard.py
  COMMENT "Generating the marsyard world and texture")
add_custom_target(marsyard ALL DEPENDS ${MARSYARD_WORLD} ${MARSYARD_TEXTURE})
install(DIRECTORY ${GENERATED}/worlds ${GENERATED}/models DESTINATION share/${PROJECT_NAME})

# Gazebo needs the share folder and the models folder on its resource path.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/resource_paths.dsv.in")

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  # Each test gets its own ROS domain, so tests running in parallel never see each other.
  ament_add_ros_isolated_pytest_test(test_logic test
    TIMEOUT 300
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
