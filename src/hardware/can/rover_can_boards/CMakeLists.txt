cmake_minimum_required(VERSION 3.8)
project(rover_can_boards)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_can_bus REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# The logic without ROS nodes: every *_logic.cpp under src/ (heartbeat, frame codec, field tables,
# trace, dump text, event ring, command mux, stop command and the tables of live and restart
# parameters).
file(GLOB_RECURSE LOGIC CONFIGURE_DEPENDS src/*_logic.cpp)
add_library(rover_can_boards_core STATIC ${LOGIC})
target_include_directories(rover_can_boards_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(rover_can_boards_core PUBLIC
  rover_can_bus::rover_can_bus_codec
  rover_can_bus::rover_can_bus_core
  rover_can_bus::rover_can_bus_parameters
  ${rover_msgs_TARGETS})
set_target_properties(rover_can_boards_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The three programs of the one node template: plugins rover_can_boards::Stm32BoardNode,
# Stm32ServoBoardNode and OdriveAxisNode, executables stm32_board_node, stm32_servo_board_node and
# odrive_axis_node. The launch
# starts one process per board.
add_library(board_component SHARED
  src/board/board_diagnostics.cpp
  src/board/board_node.cpp
  src/board/board_parameters.cpp
  src/odrive/odrive_axis_node.cpp
  src/stm32/stm32_board_node.cpp
  src/stm32/stm32_servo_board_node.cpp)
target_link_libraries(board_component PRIVATE
  rover_can_boards_core
  rover_can_bus::rover_can_bus_parameters
  ${diagnostic_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${rover_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component)
rclcpp_components_register_node(board_component
  PLUGIN "rover_can_boards::Stm32BoardNode"
  EXECUTABLE stm32_board_node)
rclcpp_components_register_node(board_component
  PLUGIN "rover_can_boards::Stm32ServoBoardNode"
  EXECUTABLE stm32_servo_board_node)
rclcpp_components_register_node(board_component
  PLUGIN "rover_can_boards::OdriveAxisNode"
  EXECUTABLE odrive_axis_node)

# The command mux in front of each board, one template on the command message: plugins
# rover_can_boards::Stm32CommandMux, Stm32ServoCommandMux and OdriveCommandMux, executables
# stm32_command_mux, stm32_servo_command_mux and odrive_command_mux. boards.launch.py starts one beside every board node.
add_library(mux_component SHARED src/mux/command_mux_node.cpp src/mux/mux_parameters.cpp)
target_link_libraries(mux_component PRIVATE
  rover_can_boards_core
  rover_can_bus::rover_can_bus_parameters
  ${std_msgs_TARGETS}
  ${rover_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component)
rclcpp_components_register_node(mux_component
  PLUGIN "rover_can_boards::Stm32CommandMux"
  EXECUTABLE stm32_command_mux)
rclcpp_components_register_node(mux_component
  PLUGIN "rover_can_boards::Stm32ServoCommandMux"
  EXECUTABLE stm32_servo_command_mux)
rclcpp_components_register_node(mux_component
  PLUGIN "rover_can_boards::OdriveCommandMux"
  EXECUTABLE odrive_command_mux)

install(TARGETS board_component mux_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# The core and its headers are exported for the tests, which are in src/tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_can_boards_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rover_can_bus rover_msgs)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
