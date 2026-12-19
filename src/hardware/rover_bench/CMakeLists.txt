cmake_minimum_required(VERSION 3.8)
project(rover_bench)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_can_bus REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# The logic without ROS nodes: every *_logic.cpp under src/ (board forms, run schedule and the table
# of live and restart parameters).
file(GLOB_RECURSE LOGIC CONFIGURE_DEPENDS src/*_logic.cpp)
add_library(rover_bench_core STATIC ${LOGIC})
target_include_directories(rover_bench_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(rover_bench_core PUBLIC
  rover_can_bus::rover_can_bus_parameters
  ${rover_msgs_TARGETS})
set_target_properties(rover_bench_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The Bench: plugin rover_bench::BenchNode, executable bench_node.
add_library(bench_component SHARED src/bench/bench_node.cpp src/bench/bench_parameters.cpp)
target_link_libraries(bench_component PRIVATE
  rover_bench_core
  rover_can_bus::rover_can_bus_parameters
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${rover_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component)
rclcpp_components_register_node(bench_component
  PLUGIN "rover_bench::BenchNode"
  EXECUTABLE bench_node)

install(TARGETS bench_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# The core and its headers are exported for the tests, which are in src/tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_bench_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rover_can_bus rover_msgs)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
