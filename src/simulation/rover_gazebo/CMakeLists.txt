cmake_minimum_required(VERSION 3.8)
project(rover_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/rover_kinematics_node.py
  scripts/rocker_coupling_node.py
  scripts/control_node.py
  scripts/gt_odom_tf.py
  scripts/gazebo_adapter.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config worlds models docs DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/resource_paths.dsv.in")

ament_package()
