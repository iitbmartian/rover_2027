cmake_minimum_required(VERSION 3.8)
project(rover_histogram_filter)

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
find_package(diagnostic_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_localization_base REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# The filter without ROS: every src/*.cpp but the node. The tests, in src/tests, link it.
file(GLOB LOGIC CONFIGURE_DEPENDS src/*.cpp)
list(FILTER LOGIC EXCLUDE REGEX "_node\\.cpp$")
add_library(rover_histogram_filter_core STATIC ${LOGIC})
target_include_directories(rover_histogram_filter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(rover_histogram_filter_core PUBLIC
  Eigen3::Eigen rover_localization_base::rover_localization_base_core)
set_target_properties(rover_histogram_filter_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(histogram_filter_component SHARED src/histogram_filter_node.cpp)
target_link_libraries(histogram_filter_component PRIVATE
  rover_histogram_filter_core
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
  rclcpp::rclcpp
  rclcpp_components::component)
rclcpp_components_register_node(histogram_filter_component
  PLUGIN "rover_histogram_filter::HistogramFilterNode"
  EXECUTABLE histogram_filter)
install(TARGETS histogram_filter_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

# The python part is what the launch file reads: the settings of the file.
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS rover_histogram_filter_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib INCLUDES DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 rover_localization_base)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)
install(FILES contract.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
