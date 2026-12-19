// What a board node has counted so far. No ROS.
#pragma once

#include <cstdint>
#include <string>

namespace rover_can_boards
{

// Example:
//   BoardCounts counts;
//   ++counts.frames_decoded;
//   counts.last_rx_refusal = "motor_state: 3 bytes, needs 8";
struct BoardCounts
{
  uint64_t requests_sent = 0;
  uint64_t replies_seen = 0;    // frames of the heartbeat reply type from the board
  uint64_t frames_seen = 0;     // every frame from the board
  uint64_t frames_decoded = 0;  // data frames that gave a state
  uint64_t frames_refused = 0;  // data frames refused (too short, a field that cannot be read)
  uint64_t commands_sent = 0;
  uint64_t commands_refused = 0;  // a value that does not fit or a frame partly set
  uint64_t frames_sent = 0;       // every frame published on the tx topic
  uint64_t brake_frames_sent = 0;
  uint64_t restarts = 0;          // rebuilds after a change of a restart parameter
  uint64_t stop_frames_sent = 0;  // safe frames sent for a restart or for a command held back
  uint64_t mobility_dropped = 0;  // mobility commands dropped while the Bench held the board
  uint64_t bench_commands = 0;    // commands of the Bench that passed
  std::string last_rx_refusal;
  std::string last_tx_refusal;
};

}  // namespace rover_can_boards
