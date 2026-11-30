cmake_minimum_required(VERSION 3.8)
project(rover_nav2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config behavior_trees launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
