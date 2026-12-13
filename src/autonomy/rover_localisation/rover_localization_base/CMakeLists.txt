cmake_minimum_required(VERSION 3.8)
project(rover_localization_base)

# the filters run at 50 Hz next to a simulator: optimised unless the build says otherwise
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# The logic without ROS (src/ without _node), which the filters and the tests also use.
file(GLOB LOGIC CONFIGURE_DEPENDS src/*.cpp)
list(FILTER LOGIC EXCLUDE REGEX "_node\\.cpp$")
add_library(rover_localization_base_core STATIC ${LOGIC})
target_include_directories(rover_localization_base_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(rover_localization_base_core PUBLIC
  Eigen3::Eigen yaml-cpp rclcpp::rclcpp ament_index_cpp::ament_index_cpp)
set_target_properties(rover_localization_base_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# One component and one executable for each src/<name>_node.cpp. The class is
# rover_localization_base::<Name>Node, for example gps_relay_node.cpp -> GpsRelayNode.
file(GLOB NODES CONFIGURE_DEPENDS src/*_node.cpp)
foreach(source ${NODES})
  get_filename_component(file ${source} NAME_WE)
  string(REGEX REPLACE "_node$" "" name ${file})
  string(REPLACE "_" ";" parts ${name})
  set(class "")
  foreach(part ${parts})
    string(SUBSTRING ${part} 0 1 first)
    string(TOUPPER ${first} first)
    string(SUBSTRING ${part} 1 -1 rest)
    string(APPEND class ${first}${rest})
  endforeach()
  add_library(${name}_component SHARED ${source})
  target_link_libraries(${name}_component PRIVATE
    rover_localization_base_core
    ${diagnostic_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${rover_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_components::component)
  rclcpp_components_register_node(${name}_component
    PLUGIN "rover_localization_base::${class}Node"
    EXECUTABLE ${name})
  install(TARGETS ${name}_component
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
endforeach()

# The python part is what the launch files read: the settings and their merge.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/noisy_wheel_odometry.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_localization_base_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 yaml-cpp rclcpp ament_index_cpp)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
