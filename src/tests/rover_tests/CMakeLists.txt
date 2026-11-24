cmake_minimum_required(VERSION 3.8)
project(rover_tests)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/stability_test.py
  scripts/measure_rover.py
  tools/run_stability_suite.sh
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # Every folder named <package>_tests is the suite of that package. A suite with a CMakeLists.txt
  # is built (gtest), any other suite is run with pytest. Each test gets its own ROS domain, so
  # tests running in parallel never see each other.
  file(GLOB SUITES CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} *_tests)
  list(REMOVE_ITEM SUITES ${PROJECT_NAME})
  foreach(suite ${SUITES})
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${suite}/CMakeLists.txt)
      add_subdirectory(${suite})
    else()
      ament_add_ros_isolated_pytest_test(${suite} ${suite} TIMEOUT 300)
    endif()
  endforeach()
endif()

ament_package()
