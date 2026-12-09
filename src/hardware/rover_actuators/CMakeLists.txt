cmake_minimum_required(VERSION 3.8)
project(rover_actuators)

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
find_package(rover_can REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Logic without ROS: every *_logic.cpp under src/ (stm32_blackpill and its class folders, odrive,
# shared). GLOB_RECURSE, since the class folders of stm32_blackpill sit one level deeper.
file(GLOB_RECURSE LOGIC CONFIGURE_DEPENDS src/*_logic.cpp)
add_library(rover_actuators_core STATIC ${LOGIC})
target_include_directories(rover_actuators_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(rover_actuators_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(rover_actuators_core PUBLIC rover_can::rover_can_codec)

# One component and one executable for each <name>_node.cpp under src/ (src/stm32_blackpill/,
# src/odrive/). The class is rover_actuators::<Name>Node with every part of the name capitalised, for
# example wheel_actuator_node.cpp -> rover_actuators::WheelActuatorNode.
file(GLOB_RECURSE NODES CONFIGURE_DEPENDS src/*_node.cpp)
foreach(source ${NODES})
  get_filename_component(file ${source} NAME_WE)
  string(REGEX REPLACE "_node$" "" name ${file})
  set(class "")
  string(REPLACE "_" ";" parts ${name})
  foreach(part ${parts})
    string(SUBSTRING ${part} 0 1 first)
    string(TOUPPER ${first} first)
    string(SUBSTRING ${part} 1 -1 rest)
    string(APPEND class "${first}${rest}")
  endforeach()
  add_library(${name}_component SHARED ${source})
  target_link_libraries(${name}_component PRIVATE
    rover_actuators_core
    ${diagnostic_msgs_TARGETS}
    ${rover_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_components::component)
  rclcpp_components_register_node(${name}_component
    PLUGIN "rover_actuators::${class}Node"
    EXECUTABLE ${name}_node)
  install(TARGETS ${name}_component
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
endforeach()

# The core and its headers are exported for the tests, which are in src/tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_actuators_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rover_can)
# drive_actuator (Python, rover_actuators/stm32_blackpill/)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/drive_actuator
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config docs launch DESTINATION share/${PROJECT_NAME})
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
