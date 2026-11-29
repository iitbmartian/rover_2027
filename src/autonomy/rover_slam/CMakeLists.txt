cmake_minimum_required(VERSION 3.8)
project(rover_slam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz docs DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
