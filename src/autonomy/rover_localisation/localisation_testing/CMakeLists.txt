cmake_minimum_required(VERSION 3.8)
project(localisation_testing)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/compare_filters.py
  scripts/compare_in_sim.py
  scripts/localisation_gui.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)

# The simulator tests in sim/ are not part of colcon test: each takes minutes and needs Gazebo.
# Run them with rover test --layer sim localisation_testing. The unit tests of this package are in
# src/tests/<layer>/autonomy/rover_localisation/localisation_testing, run by rover_tests like those of every package.

ament_package()
