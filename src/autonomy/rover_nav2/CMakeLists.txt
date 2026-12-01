cmake_minimum_required(VERSION 3.8)
project(rover_nav2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/goal_cancel DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config behavior_trees launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
