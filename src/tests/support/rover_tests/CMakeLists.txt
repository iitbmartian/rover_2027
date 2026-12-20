cmake_minimum_required(VERSION 3.8)
project(rover_tests)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The simulator checks sit with the sim tests; this package installs them.
set(CHECKS ${CMAKE_CURRENT_SOURCE_DIR}/../../sim/checks)
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR ${CHECKS}/${PROJECT_NAME})

install(PROGRAMS
  ${CHECKS}/scripts/stability_test.py
  ${CHECKS}/scripts/measure_rover.py
  ${CHECKS}/scripts/autonomy_check.py
  ${CHECKS}/scripts/scripted_drive.py
  ${CHECKS}/scripts/estimation_check.py
  ${CHECKS}/run_stability_suite.sh
  ${CMAKE_CURRENT_SOURCE_DIR}/../../sim/bringup/rover_bringup/sim_stack.launch.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${CHECKS}/docs DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # src/tests/<layer>/<path>/<package>/ holds the tests of src/<path>/<package> in that layer.
  # A suite with a CMakeLists.txt is built (gtest), any other is run with pytest. Each test gets its
  # own ROS domain, so tests running in parallel never see each other.
  # ROVER_SUITES (CI, a narrowed build) names the packages whose C++ suites are compiled; the
  # others may not be built. Empty compiles all.
  separate_arguments(narrowed UNIX_COMMAND "$ENV{ROVER_SUITES}")
  foreach(layer unit ros2 sim)
    set(root ${CMAKE_CURRENT_SOURCE_DIR}/../../${layer})
    file(GLOB_RECURSE FOUND CONFIGURE_DEPENDS RELATIVE ${root}
      ${root}/*/test_*.py ${root}/*/CMakeLists.txt)
    set(SUITES "")
    foreach(file ${FOUND})
      # system, firmware and checks hold no package suite
      if(NOT file MATCHES "^(system|firmware|checks)/")
        get_filename_component(folder ${file} DIRECTORY)
        list(APPEND SUITES ${root}/${folder})
      endif()
    endforeach()
    list(REMOVE_DUPLICATES SUITES)
    foreach(suite ${SUITES})
      get_filename_component(name ${suite} NAME)
      file(GLOB CASES CONFIGURE_DEPENDS ${suite}/test_*.py)
      list(FIND narrowed ${name} wanted)
      if(EXISTS ${suite}/CMakeLists.txt)
        if(narrowed AND wanted EQUAL -1)
          continue()
        endif()
        add_subdirectory(${suite} ${CMAKE_CURRENT_BINARY_DIR}/${name}_${layer})
      elseif(CASES)
        ament_add_ros_isolated_pytest_test(${name}_${layer}_tests ${suite} TIMEOUT 420)
      endif()
    endforeach()
  endforeach()
  # launched systems, against their expectations.yaml
  file(GLOB SYSTEMS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../../ros2/system/*/expectations.yaml)
  foreach(expectations ${SYSTEMS})
    get_filename_component(suite ${expectations} DIRECTORY)
    get_filename_component(name ${suite} NAME)
    ament_add_ros_isolated_pytest_test(system_${name} ${suite} TIMEOUT 420)
  endforeach()
endif()

ament_package()
