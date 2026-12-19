find_package(rover_can_bus REQUIRED)
find_package(std_msgs REQUIRED)
foreach(name test_board_counters test_bus_stats_message test_config test_cpu_affinity test_driver
    test_driver_dump test_event_log test_frame_trace test_histogram test_tx_queue test_watchdog)
  ament_add_ros_isolated_gtest(rover_can_bus_${name} ${name}.cpp)
  if(TARGET rover_can_bus_${name})
    target_link_libraries(rover_can_bus_${name} rover_can_bus::rover_can_bus_core)
  endif()
endforeach()
foreach(name test_control test_csv_log test_health)
  ament_add_ros_isolated_gtest(rover_can_bus_${name} ${name}.cpp)
  if(TARGET rover_can_bus_${name})
    target_link_libraries(rover_can_bus_${name} rover_can_bus::rover_can_bus_manager_core)
  endif()
endforeach()
foreach(name test_live_parameters test_parameter_checks test_parameter_reader test_state_subscription)
  ament_add_ros_isolated_gtest(rover_can_bus_${name} ${name}.cpp)
  if(TARGET rover_can_bus_${name})
    target_link_libraries(rover_can_bus_${name}
      rover_can_bus::rover_can_bus_parameters ${std_msgs_TARGETS})
  endif()
endforeach()
foreach(name test_codec test_stream test_wheel_names)
  ament_add_ros_isolated_gtest(rover_can_bus_${name} ${name}.cpp)
  if(TARGET rover_can_bus_${name})
    target_link_libraries(rover_can_bus_${name} rover_can_bus::rover_can_bus_codec)
  endif()
endforeach()
# the supervisor and the doctor: their rules, checks and collectors, with the fakes of fakes/
foreach(name test_board_beats test_board_collector test_bus_tracker test_can_doctor
    test_can_messages
    test_can_summary test_board_layout test_can_supervisor_logic test_command_plan test_controller_collector
    test_direct_rows test_driver_keeper test_flight_recorder test_frame_topics
    test_interface_collector test_open_call test_power_collector test_snapshot_names
    test_status_text)
  ament_add_ros_isolated_gtest(rover_can_bus_${name} ${name}.cpp)
  if(TARGET rover_can_bus_${name})
    target_link_libraries(rover_can_bus_${name} rover_can_bus::rover_can_bus_supervisor_core)
    target_include_directories(rover_can_bus_${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  endif()
endforeach()
# the parameters of the supervisor and the command line tools, which read the installed files of
# rover_configs
foreach(name test_config_files test_control_arguments test_supervisor_parameters)
  ament_add_ros_isolated_gtest(rover_can_bus_${name} ${name}.cpp)
  if(TARGET rover_can_bus_${name})
    target_link_libraries(rover_can_bus_${name}
      rover_can_bus::rover_can_bus_supervisor_ros rover_can_bus::rover_can_bus_tools)
  endif()
endforeach()
# the Python tests of this suite: a suite with a CMakeLists.txt has to register them itself
ament_add_ros_isolated_pytest_test(rover_can_bus_unit_tests ${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 300)
