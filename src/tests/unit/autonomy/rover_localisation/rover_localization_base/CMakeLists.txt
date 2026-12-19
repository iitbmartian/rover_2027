find_package(rover_localization_base REQUIRED)
file(GLOB CASES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/test_*.cpp)
foreach(source ${CASES})
  get_filename_component(name ${source} NAME_WE)
  ament_add_ros_isolated_gtest(rover_localization_base_${name} ${source})
  if(TARGET rover_localization_base_${name})
    target_link_libraries(rover_localization_base_${name}
      rover_localization_base::rover_localization_base_core)
  endif()
endforeach()
# the Python tests of this suite: a suite with a CMakeLists.txt has to register them itself
ament_add_ros_isolated_pytest_test(rover_localization_base_tests ${CMAKE_CURRENT_LIST_DIR} TIMEOUT 300)
