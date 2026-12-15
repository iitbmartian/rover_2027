// What is known of one wheel board beside its measurements: limit switches and the state of its
// heartbeat reply, as the flags of rover_msgs/WheelBoardState. No ROS.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace rover_sensors
{

// Bit numbers of heartbeat_reply.state. The one home of the numbers is settings.state_bits in
// configs/can/boards.yaml (class wheel), so no default is written here.
struct StateBits
{
  int restarted;
  int limit_left;
  int limit_right;
  int steer_cut;
  int filter_fault;
};

// Example:
//   BoardState board(StateBits{0, 1, 2, 3, 4}, 1, -1);   // version 1, config hash not checked
//   board.reply(0, 1, 0x1234);
//   board.flags();                          // kReady
class BoardState
{
public:
  // The values of rover_msgs/WheelBoardState.
  static constexpr uint8_t kReady = 1;
  static constexpr uint8_t kLimitLeft = 2;
  static constexpr uint8_t kLimitRight = 4;
  static constexpr uint8_t kSteerCut = 8;
  static constexpr uint8_t kFilterFault = 16;

  BoardState() = default;
  // config_hash below zero: not checked.
  BoardState(StateBits bits, int protocol_version, int config_hash);

  void reply(int state, int protocol_version, int config_hash);
  void limit(bool left, bool right);

  uint8_t flags() const;
  bool left() const {return left_;}
  bool right() const {return right_;}
  // Why the board is not ready, empty when it is.
  std::string not_ready() const;

private:
  StateBits bits_{};
  int version_wanted_ = 0;
  int hash_wanted_ = -1;
  std::optional<int> state_;  // of the newest reply
  int version_ = 0;
  int hash_ = 0;
  bool left_ = false;
  bool right_ = false;
};

}  // namespace rover_sensors
