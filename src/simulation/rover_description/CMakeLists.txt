cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config rviz
        DESTINATION share/${PROJECT_NAME})

# The generators need the original CAD export, which is not kept in the repository.
install(PROGRAMS tools/derive_ratios.py tools/generate_description.py
        DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py TIMEOUT 180)
endif()

ament_package()
