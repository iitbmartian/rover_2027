cmake_minimum_required(VERSION 3.8)
project(rover_configs)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

ament_python_install_package(${PROJECT_NAME})
# The YAML data stays in configs/ at the repository root, outside this package folder.
set(CONFIGS_DATA ${CMAKE_CURRENT_SOURCE_DIR}/../../../configs)
install(DIRECTORY ${CONFIGS_DATA}/can ${CONFIGS_DATA}/mobility ${CONFIGS_DATA}/arm
        ${CONFIGS_DATA}/health ${CONFIGS_DATA}/bench ${CONFIGS_DATA}/joints
        ${CONFIGS_DATA}/cameras ${CONFIGS_DATA}/comms
        DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/config_hashes DESTINATION lib/${PROJECT_NAME})

# One parameter file per node, built from the YAML above: share/rover_configs/ros/<node>.yaml.
# Run again on every build, so an edit of configs/ reaches the nodes after colcon build.
set(ROS_FILES ${CMAKE_CURRENT_BINARY_DIR}/ros)
add_custom_target(node_parameters ALL
  COMMAND ${CMAKE_COMMAND} -E remove_directory ${ROS_FILES}
  COMMAND ${CMAKE_COMMAND} -E env PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ${Python3_EXECUTABLE} -m rover_configs.write_parameters ${ROS_FILES} --root ${CONFIGS_DATA}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "rover_configs: writing node parameter files")
install(DIRECTORY ${ROS_FILES}/ DESTINATION share/${PROJECT_NAME}/ros)

ament_package()
