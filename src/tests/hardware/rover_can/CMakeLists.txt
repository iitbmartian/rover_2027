find_package(rover_can REQUIRED)
foreach(name test_config test_cpu_affinity test_driver test_histogram test_tx_queue test_watchdog)
  ament_add_ros_isolated_gtest(rover_can_${name} ${name}.cpp)
  if(TARGET rover_can_${name})
    target_link_libraries(rover_can_${name} rover_can::rover_can_core)
  endif()
endforeach()
# the Python tests of this suite: a suite with a CMakeLists.txt has to register them itself
ament_add_ros_isolated_pytest_test(rover_can_tests ${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 300)
