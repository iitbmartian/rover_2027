cmake_minimum_required(VERSION 3.8)
project(rover_can)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

# What the nodes that read or send the boards' frames share: the byte codec, the heartbeat sum and
# the heartbeat numbers, and header only parameter and diagnostics helpers (include/rover_can/codec,
# those need rclcpp). The driver decodes nothing, it uses the codec only to write heartbeats.
add_library(rover_can_codec STATIC
  src/codec/codec.cpp
  src/codec/heartbeat_logic.cpp
  src/codec/heartbeat_source_logic.cpp)
target_include_directories(rover_can_codec PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(rover_can_codec PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Everything that needs no ROS.
add_library(rover_can_core STATIC
  src/config.cpp
  src/cpu_affinity.cpp
  src/driver.cpp
  src/heartbeats.cpp
  src/socket_can.cpp
  src/tx_queue.cpp
  src/watchdog.cpp)
target_include_directories(rover_can_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_core PUBLIC Threads::Threads rover_can_codec)
set_target_properties(rover_can_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(can_bus_component SHARED src/can_bus_node.cpp)
target_link_libraries(can_bus_component PRIVATE
  rover_can_core
  ${diagnostic_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${rover_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle)
# Registers the component and builds the standalone executable.
rclcpp_components_register_node(can_bus_component
  PLUGIN "rover_can::CanBusNode"
  EXECUTABLE can_bus)

# The manager beside the driver: its logic needs no ROS, its node runs in a process of its own.
add_library(rover_can_manager_core STATIC
  src/control.cpp
  src/csv_log.cpp
  src/health.cpp)
target_include_directories(rover_can_manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_manager_core PUBLIC rover_can_core)

add_executable(can_manager src/can_manager_node.cpp)
target_link_libraries(can_manager PRIVATE
  rover_can_manager_core
  ${diagnostic_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${rover_msgs_TARGETS}
  ${std_srvs_TARGETS}
  rclcpp::rclcpp)
install(TARGETS can_manager DESTINATION lib/${PROJECT_NAME})
# The supervisor is Python: its node and rules are the package rover_can_supervisor.
ament_python_install_package(rover_can_supervisor)
install(PROGRAMS scripts/can_control scripts/can_supervisor scripts/can_doctor DESTINATION lib/${PROJECT_NAME})

# The core and its headers are exported for the tests, which are in src/tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_can_core rover_can_manager_core rover_can_codec EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Threads diagnostic_msgs rclcpp rover_msgs)

install(TARGETS can_bus_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(PROGRAMS scripts/setup_can.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
