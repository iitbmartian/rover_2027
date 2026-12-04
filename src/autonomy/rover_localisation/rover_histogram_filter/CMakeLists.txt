cmake_minimum_required(VERSION 3.8)
project(rover_histogram_filter)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/histogram_filter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
