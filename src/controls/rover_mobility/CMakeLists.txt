cmake_minimum_required(VERSION 3.8)
project(rover_mobility)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/swerve_kinematics
  scripts/wheel_controller
  scripts/wheel_odometry
  scripts/estop
  scripts/teleop_rover
  scripts/teleop_rover_gui
  scripts/teleop_joy
  scripts/teleop_keys
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
