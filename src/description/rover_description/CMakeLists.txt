cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config rviz launch DESTINATION share/${PROJECT_NAME})

# The generators need the CAD export, which is not kept in the repository.
install(PROGRAMS tools/derive_ratios.py tools/generate_description.py DESTINATION lib/${PROJECT_NAME})

ament_package()
