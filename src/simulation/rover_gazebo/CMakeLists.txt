cmake_minimum_required(VERSION 3.8)
project(rover_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(effort_controllers REQUIRED)
find_package(forward_command_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# the law, no ROS
add_library(rocker_coupler STATIC src/rocker_coupler.cpp)
target_include_directories(rocker_coupler PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(rocker_coupler PROPERTIES POSITION_INDEPENDENT_CODE ON)

# the controllers that run inside the simulator's control loop: the suspension hold and the effort
# controller of the driven joints
add_library(rover_gazebo_controllers SHARED
  src/rocker_hold_controller.cpp src/timed_effort_controller.cpp)
target_include_directories(rover_gazebo_controllers PRIVATE include)
target_link_libraries(rover_gazebo_controllers rocker_coupler yaml-cpp)
ament_target_dependencies(rover_gazebo_controllers
  ament_index_cpp controller_interface effort_controllers forward_command_controller pluginlib
  rclcpp realtime_tools std_msgs)
pluginlib_export_plugin_description_file(controller_interface rocker_hold_plugin.xml)
install(TARGETS rover_gazebo_controllers LIBRARY DESTINATION lib)

# the law and its header are exported for the tests, which are in src/tests
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rocker_coupler EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/gazebo_adapter.py
  scripts/gt_odom_tf.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config worlds models docs launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/resource_paths.dsv.in")

ament_package()
