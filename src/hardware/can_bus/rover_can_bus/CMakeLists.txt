cmake_minimum_required(VERSION 3.8)
project(rover_can_bus)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

# One block per library. Sources are listed, not globbed: a source in a sub-folder would be left
# out by a one-level glob and the build would still succeed.

# What the nodes that read or send the boards' frames share: the byte codec, the heartbeat sum and
# the heartbeat numbers, and header only parameter and diagnostics helpers (include/rover_can_bus/codec,
# those need rclcpp). The driver decodes nothing, it uses the codec only to write heartbeats.
add_library(rover_can_bus_codec STATIC
  src/codec/codec.cpp
  src/codec/heartbeat_logic.cpp
  src/codec/heartbeat_source_logic.cpp)
target_include_directories(rover_can_bus_codec PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(rover_can_bus_codec PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The frame, the bus behind an interface, the SocketCAN socket, and what each board may be sent
# (board_rules). Used by the driver and the manager. No ROS.
add_library(rover_can_bus_frame STATIC
  src/board_rules/board_specs.cpp
  src/board_rules/bus_map.cpp
  src/frame/interface_counters.cpp
  src/frame/socket_can.cpp)
target_include_directories(rover_can_bus_frame PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(rover_can_bus_frame PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The take-up of parameter changes, shared by the driver and the manager: the checks of a new value,
# the live values applied at once and the one restart that several changes of a restart value share.
add_library(rover_can_bus_parameters STATIC
  src/parameters/live_parameters.cpp
  src/parameters/parameter_checks.cpp
  src/parameters/parameter_reader.cpp)
target_include_directories(rover_can_bus_parameters PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_bus_parameters PUBLIC rclcpp::rclcpp)
set_target_properties(rover_can_bus_parameters PROPERTIES POSITION_INDEPENDENT_CODE ON)

# What the driver needs that is not a node: the two threads and what they share, the queue and the
# watchdog, the heartbeats, the settings, the check of the tx topics, and the report: verdict, event
# log, frame trace, dump text and the bus statistics message.
add_library(rover_can_bus_core STATIC
  src/can_bus/bus_settings.cpp
  src/can_bus/driver/board_counters.cpp
  src/can_bus/driver/board_gate.cpp
  src/can_bus/driver/board_restarts.cpp
  src/can_bus/driver/bus_link.cpp
  src/can_bus/driver/driver.cpp
  src/can_bus/driver/live_timings.cpp
  src/can_bus/driver/receiver.cpp
  src/can_bus/driver/sender.cpp
  src/can_bus/driver/tx_feed.cpp
  src/can_bus/heartbeat/heartbeats.cpp
  src/can_bus/queue/command_watchdog.cpp
  src/can_bus/queue/tx_queue.cpp
  src/can_bus/report/bus_stats_message.cpp
  src/can_bus/report/bus_verdict.cpp
  src/can_bus/report/driver_dump.cpp
  src/can_bus/report/event_log.cpp
  src/can_bus/report/frame_trace.cpp
  src/can_bus/threads/cpu_affinity.cpp
  src/can_bus/threads/realtime_priority.cpp
  src/can_bus/topics/tx_check.cpp)
target_include_directories(rover_can_bus_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_bus_core PUBLIC
  Threads::Threads rover_can_bus_codec rover_can_bus_frame ${rover_msgs_TARGETS})
set_target_properties(rover_can_bus_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The driver node: the wiring and the parts that need ROS.
add_library(can_bus_component SHARED
  src/can_bus/can_bus_node.cpp
  src/can_bus/bus_parameters.cpp
  src/can_bus/live/bus_parameter_table.cpp
  src/can_bus/report/bus_diagnostics.cpp
  src/can_bus/topics/board_gate_service.cpp
  src/can_bus/topics/board_topics.cpp)
target_link_libraries(can_bus_component PRIVATE
  rover_can_bus_core
  rover_can_bus_parameters
  ${diagnostic_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${rover_msgs_TARGETS}
  ${std_srvs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle)
# Registers the component and builds the standalone executable.
rclcpp_components_register_node(can_bus_component
  PLUGIN "rover_can_bus::CanBusNode"
  EXECUTABLE can_bus)

# The manager beside the driver: its logic needs no ROS, its node runs in a process of its own.
add_library(rover_can_bus_manager_core STATIC
  src/can_manager/control/board_names.cpp
  src/can_manager/control/controller.cpp
  src/can_manager/health/board_checks.cpp
  src/can_manager/health/board_lines.cpp
  src/can_manager/health/bus_load.cpp
  src/can_manager/health/bus_monitor.cpp
  src/can_manager/health/frame_tally.cpp
  src/can_manager/health/health_rules.cpp
  src/can_manager/health/heartbeat_check.cpp
  src/can_manager/report/csv_log.cpp)
target_include_directories(rover_can_bus_manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_bus_manager_core PUBLIC rover_can_bus_frame)

# The supervisor's rules and the doctor's checks as plain classes; status/status_message.cpp
# converts them to rover_msgs and diagnostic_msgs messages.
add_library(rover_can_bus_supervisor_core STATIC
  src/can_doctor/can_doctor.cpp
  src/can_doctor/checks/board_checks.cpp
  src/can_doctor/checks/bus_checks.cpp
  src/can_doctor/checks/doctor_hints.cpp
  src/can_doctor/direct_rows.cpp
  src/can_doctor/verdict.cpp
  src/can_supervisor/collectors/boards/board_collector.cpp
  src/can_supervisor/collectors/boards/board_detail.cpp
  src/can_supervisor/collectors/boards/board_layout.cpp
  src/can_supervisor/collectors/boards/board_plans.cpp
  src/can_supervisor/collectors/collector_set.cpp
  src/can_supervisor/collectors/machine/controller_collector.cpp
  src/can_supervisor/collectors/machine/interface_collector.cpp
  src/can_supervisor/collectors/machine/link_json.cpp
  src/can_supervisor/collectors/machine/power_collector.cpp
  src/can_supervisor/collectors/machine_ports.cpp
  src/can_supervisor/collectors/process_runner.cpp
  src/can_supervisor/collectors/recorder/flight_recorder.cpp
  src/can_supervisor/collectors/recorder/snapshot_names.cpp
  src/can_supervisor/collectors/recorder/snapshot_trigger.cpp
  src/can_supervisor/control/command_plan.cpp
  src/can_supervisor/control/driver_keeper.cpp
  src/can_supervisor/control/supervisor_rules.cpp
  src/can_supervisor/links/bus_watch.cpp
  src/can_supervisor/links/frame_topics.cpp
  src/can_supervisor/links/open_call.cpp
  src/can_supervisor/plain_text.cpp
  src/can_supervisor/status/bus_rows.cpp
  src/can_supervisor/status/bus_tracker.cpp
  src/can_supervisor/status/can_summary.cpp
  src/can_supervisor/status/readings.cpp
  src/can_supervisor/status/status_message.cpp
  src/can_supervisor/status/status_text.cpp
  src/can_supervisor/status/values.cpp)
target_include_directories(rover_can_bus_supervisor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_bus_supervisor_core PUBLIC
  rover_can_bus_codec
  nlohmann_json::nlohmann_json
  ${diagnostic_msgs_TARGETS}
  ${rover_msgs_TARGETS})
set_target_properties(rover_can_bus_supervisor_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The supervisor's parameters as the node, the doctor and can_control read them: the settings, the
# buses and the board layouts.
add_library(rover_can_bus_supervisor_ros STATIC
  src/can_supervisor/collectors/boards/board_parameters.cpp
  src/can_supervisor/links/watch_parameters.cpp
  src/can_supervisor/supervisor_parameters.cpp)
target_include_directories(rover_can_bus_supervisor_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_bus_supervisor_ros PUBLIC
  rover_can_bus_supervisor_core
  rover_can_bus_parameters
  rclcpp::rclcpp)
set_target_properties(rover_can_bus_supervisor_ros PROPERTIES POSITION_INDEPENDENT_CODE ON)

# What can_doctor and can_control share: the installed parameter files and the command line.
add_library(rover_can_bus_tools STATIC
  src/can_control/control_arguments.cpp
  src/can_tools/config_files.cpp
  src/can_tools/tool_parameters.cpp)
target_include_directories(rover_can_bus_tools PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_bus_tools PUBLIC
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp)
set_target_properties(rover_can_bus_tools PROPERTIES POSITION_INDEPENDENT_CODE ON)


add_executable(can_manager
  src/can_manager/can_manager_node.cpp
  src/can_manager/manager_parameters.cpp
  src/can_manager/live/manager_parameter_table.cpp
  src/can_manager/control/control_service.cpp
  src/can_manager/control/ros_driver_links.cpp
  src/can_manager/listen/bus_listener.cpp
  src/can_manager/listen/driver_report.cpp
  src/can_manager/report/health_diagnostics.cpp
  src/can_manager/report/health_log.cpp
  src/can_manager/report/health_message.cpp)
target_link_libraries(can_manager PRIVATE
  rover_can_bus_manager_core
  rover_can_bus_parameters
  ${diagnostic_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${rover_msgs_TARGETS}
  ${std_srvs_TARGETS}
  rclcpp::rclcpp)
install(TARGETS can_manager DESTINATION lib/${PROJECT_NAME})

add_executable(can_supervisor
  src/can_supervisor/can_supervisor_main.cpp
  src/can_supervisor/can_supervisor_node.cpp
  src/can_supervisor/links/bus_links.cpp
  src/can_supervisor/live/supervisor_parameter_table.cpp)
target_link_libraries(can_supervisor PRIVATE
  rover_can_bus_supervisor_ros
  rover_can_bus_parameters
  ${diagnostic_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${rover_msgs_TARGETS}
  ${std_srvs_TARGETS}
  rclcpp::rclcpp)

add_executable(can_doctor src/can_doctor/can_doctor_main.cpp)
target_link_libraries(can_doctor PRIVATE
  rover_can_bus_supervisor_ros
  rover_can_bus_tools
  ${diagnostic_msgs_TARGETS}
  rclcpp::rclcpp)

add_executable(can_control src/can_control/can_control_main.cpp)
target_link_libraries(can_control PRIVATE
  rover_can_bus_supervisor_ros
  rover_can_bus_tools
  ${rover_msgs_TARGETS}
  rclcpp::rclcpp)

install(TARGETS can_supervisor can_doctor can_control DESTINATION lib/${PROJECT_NAME})

# The core and its headers are exported for the tests, which are in src/tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_can_bus_core rover_can_bus_manager_core rover_can_bus_frame rover_can_bus_codec
  rover_can_bus_parameters rover_can_bus_supervisor_core rover_can_bus_supervisor_ros rover_can_bus_tools
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Threads ament_index_cpp diagnostic_msgs nlohmann_json rclcpp rover_msgs)

install(TARGETS can_bus_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(PROGRAMS scripts/setup_can.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
