find_package(rover_gazebo REQUIRED)
ament_add_ros_isolated_gtest(rover_gazebo_test_rocker_coupler test_rocker_coupler.cpp)
if(TARGET rover_gazebo_test_rocker_coupler)
  target_link_libraries(rover_gazebo_test_rocker_coupler rover_gazebo::rocker_coupler)
endif()
# the Python tests of this suite: a suite with a CMakeLists.txt has to register them itself
ament_add_ros_isolated_pytest_test(rover_gazebo_tests ${CMAKE_CURRENT_LIST_DIR} TIMEOUT 300)
