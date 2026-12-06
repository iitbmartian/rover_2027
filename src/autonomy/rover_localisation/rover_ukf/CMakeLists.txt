cmake_minimum_required(VERSION 3.8)
project(rover_ukf)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
