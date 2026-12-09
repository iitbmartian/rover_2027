#include "rover_sensors/stm32_blackpill/wheel/board_state.hpp"

namespace rover_sensors
{

namespace
{

bool bit(int state, int number) {return (state >> number & 1) != 0;}

}  // namespace

BoardState::BoardState(StateBits bits, int protocol_version, int config_hash)
: bits_(bits), version_wanted_(protocol_version), hash_wanted_(config_hash) {}

void BoardState::reply(int state, int protocol_version, int config_hash)
{
  state_ = state;
  version_ = protocol_version;
  hash_ = config_hash;
  left_ = bit(state, bits_.limit_left);
  right_ = bit(state, bits_.limit_right);
}

void BoardState::limit(bool left, bool right)
{
  left_ = left;
  right_ = right;
}

std::string BoardState::not_ready() const
{
  if (!state_) {
    return "no heartbeat reply yet";
  }
  if (bit(*state_, bits_.restarted)) {
    return "restarted";
  }
  if (version_ != version_wanted_) {
    return "protocol version " + std::to_string(version_);
  }
  if (hash_wanted_ >= 0 && hash_ != hash_wanted_) {
    return "flashed with another configuration";
  }
  return "";
}

uint8_t BoardState::flags() const
{
  uint8_t flags = not_ready().empty() ? kReady : 0;
  flags |= left_ ? kLimitLeft : 0;
  flags |= right_ ? kLimitRight : 0;
  if (state_) {
    flags |= bit(*state_, bits_.steer_cut) ? kSteerCut : 0;
    flags |= bit(*state_, bits_.filter_fault) ? kFilterFault : 0;
  }
  return flags;
}

}  // namespace rover_sensors
