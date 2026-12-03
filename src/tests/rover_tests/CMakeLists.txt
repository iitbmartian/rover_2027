cmake_minimum_required(VERSION 3.8)
project(rover_tests)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/stability_test.py
  scripts/measure_rover.py
  scripts/autonomy_check.py
  scripts/scripted_drive.py
  scripts/estimation_check.py
  scripts/check_wheel_feedback.py
  tools/run_stability_suite.sh
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # The tests mirror src: src/tests/<group>/<package>/ holds the suite of src/<group>/<package>.
  # A suite with a CMakeLists.txt is built (gtest), any other is run with pytest. Each test gets its
  # own ROS domain, so tests running in parallel never see each other.
  foreach(group interfaces autonomy simulation hardware controls bringup)
    file(GLOB SUITES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../${group}/*)
    foreach(suite ${SUITES})
      get_filename_component(name ${suite} NAME)
      if(EXISTS ${suite}/CMakeLists.txt)
        add_subdirectory(${suite} ${CMAKE_CURRENT_BINARY_DIR}/${name}_tests)
      elseif(IS_DIRECTORY ${suite})
        ament_add_ros_isolated_pytest_test(${name}_tests ${suite} TIMEOUT 300)
      endif()
    endforeach()
  endforeach()
endif()

ament_package()
