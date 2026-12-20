find_package(rover_can_boards REQUIRED)
foreach(name test_heartbeat test_frame_decoder test_frame_encoder test_fields
  test_board_events test_board_dump test_board_trace test_board_parameter_table test_command_mux
  test_mux_parameter_table test_stop_command test_state_batch)
  ament_add_ros_isolated_gtest(rover_can_boards_${name} ${name}.cpp)
  if(TARGET rover_can_boards_${name})
    target_link_libraries(rover_can_boards_${name} rover_can_boards::rover_can_boards_core)
  endif()
endforeach()
