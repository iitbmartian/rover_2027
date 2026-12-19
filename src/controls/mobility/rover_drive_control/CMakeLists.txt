cmake_minimum_required(VERSION 3.8)
project(rover_drive_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/swerve_kinematics
  scripts/wheel_controller
  scripts/wheel_odometry
  scripts/model_joints
  scripts/mobility_health
  scripts/wheel_boards
  scripts/calibrate_wheel
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
