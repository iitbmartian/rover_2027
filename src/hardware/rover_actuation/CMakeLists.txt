cmake_minimum_required(VERSION 3.8)
project(rover_actuation)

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
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Logic without ROS: every src/*_logic.cpp and the codec.
file(GLOB LOGIC CONFIGURE_DEPENDS src/codec.cpp src/*_logic.cpp)
add_library(rover_actuation_core STATIC ${LOGIC})
target_include_directories(rover_actuation_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(rover_actuation_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# One component and one executable for each src/<name>_node.cpp. The class is
# rover_actuation::<Name>Node, for example wheel_node.cpp -> rover_actuation::WheelNode.
file(GLOB NODES CONFIGURE_DEPENDS src/*_node.cpp)
foreach(source ${NODES})
  get_filename_component(file ${source} NAME_WE)
  string(REGEX REPLACE "_node$" "" name ${file})
  string(SUBSTRING ${name} 0 1 first)
  string(TOUPPER ${first} first)
  string(SUBSTRING ${name} 1 -1 rest)
  add_library(${name}_component SHARED ${source})
  target_link_libraries(${name}_component PRIVATE
    rover_actuation_core
    ${diagnostic_msgs_TARGETS}
    ${rover_msgs_TARGETS}
    ${std_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_components::component)
  rclcpp_components_register_node(${name}_component
    PLUGIN "rover_actuation::${first}${rest}Node"
    EXECUTABLE ${name}_node)
  install(TARGETS ${name}_component
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
endforeach()

# The core and its headers are exported for the tests, which are in src/tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_actuation_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
# the drive adapters of every target (real, Gazebo, Unity, mock) and the bench stand in for the boards (Python)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/can_adapter
  scripts/gazebo_adapter.py
  scripts/unity_adapter.py
  scripts/mock_adapter
  scripts/elec_fake_wheels
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch docs DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
