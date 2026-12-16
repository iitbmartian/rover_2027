// Checks the heartbeat replies of a board against the requests sent to it. No ROS.
#pragma once

#include "rover_can_bus/can_manager/health/board_state.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// A board with a heartbeat_request answers with the sum of the bytes of the request, cut to the
// reply's length. The two newest sums are kept: a reply may be late by one.
//
// Example:
//   HeartbeatCheck::note_request(board, request_frame);
//   const bool right = HeartbeatCheck::reply_right(board, reply_frame, type, true);
class HeartbeatCheck
{
public:
  // A request frame to the board was seen: its sum and time are remembered.
  static void note_request(BoardState & board, const Frame & frame);

  // Whether a heartbeat reply is right. With a request configured it has to match the sum of one of
  // the two newest requests, and board.heartbeat_delay is set to the time since that request.
  static bool reply_right(
    BoardState & board, const Frame & frame, const FrameType & type, bool right_length);
};

}  // namespace rover_can_bus
