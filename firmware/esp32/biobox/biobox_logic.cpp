#include "biobox_logic.hpp"

#include <string.h>

namespace biobox
{

namespace
{

constexpr uint8_t kUnrequested = 0;  // the token of a state nobody asked for

// Unsigned subtraction stays correct when the 32-bit millisecond counter wraps.
bool Expired(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms)
{
  if (timeout_ms == 0) {return false;}
  return static_cast<uint32_t>(now_ms - since_ms) >= timeout_ms;
}

void PutU32(uint32_t value, uint8_t * out)
{
  for (int i = 0; i < 4; ++i) {
    out[i] = static_cast<uint8_t>(value >> (8 * i));
  }
}

}  // namespace

// ---- Wire

bool Wire::DecodeRelayCommand(const uint8_t * data, size_t length, RelayCommand * command)
{
  if (length != RELAY_COMMAND_LENGTH) {return false;}
  command->led = data[0];
  command->peltier = data[1];
  return true;
}

bool Wire::DecodeStateRequest(const uint8_t * data, size_t length, uint8_t * token)
{
  if (length != STATE_REQUEST_LENGTH) {return false;}
  *token = data[0];
  return true;
}

size_t Wire::EncodeState(uint8_t token, uint8_t led, uint8_t peltier, uint8_t * out)
{
  out[0] = token;
  out[1] = led;
  out[2] = peltier;
  return STATE_LENGTH;
}

size_t Wire::EncodeFeedHeader(
  uint32_t capture_ms, uint32_t sequence, uint32_t jpeg_length,
  uint8_t * out)
{
  out[0] = FEED_TYPE;
  PutU32(capture_ms, out + 1);
  PutU32(sequence, out + 5);
  PutU32(jpeg_length, out + 9);
  return FEED_HEADER_BYTES;
}

// ---- Controller

Controller::Controller(uint32_t led_timeout_ms, uint32_t peltier_timeout_ms)
: led_timeout_ms_(led_timeout_ms), peltier_timeout_ms_(peltier_timeout_ms) {}

bool Controller::Apply(const RelayCommand & command, uint32_t now_ms)
{
  if (command.led > 1 || command.peltier > 1) {return false;}
  led_ = (command.led == 1);
  if (led_) {led_refreshed_ms_ = now_ms;}
  peltier_ = (command.peltier == 1);
  if (peltier_) {peltier_refreshed_ms_ = now_ms;}
  return true;
}

bool Controller::Tick(uint32_t now_ms)
{
  bool changed = false;
  if (led_ && Expired(now_ms, led_refreshed_ms_, led_timeout_ms_)) {
    led_ = false;
    changed = true;
  }
  if (peltier_ && Expired(now_ms, peltier_refreshed_ms_, peltier_timeout_ms_)) {
    peltier_ = false;
    changed = true;
  }
  return changed;
}

// ---- PacketReader

size_t PacketReader::Push(const uint8_t * data, size_t length)
{
  const size_t room = PACKET_BUFFER_BYTES - held_;
  const size_t taken = length < room ? length : room;
  memcpy(buffer_ + held_, data, taken);
  held_ += taken;
  return taken;
}

PacketReader::Status PacketReader::Next(uint8_t * type, uint8_t * data, size_t * length)
{
  if (held_ < PACKET_HEADER_BYTES) {return Status::kNone;}
  const size_t data_length = buffer_[1];
  if (data_length > PACKET_DATA_MAX_BYTES) {return Status::kBad;}
  const size_t total = PACKET_HEADER_BYTES + data_length;
  if (held_ < total) {return Status::kNone;}
  *type = buffer_[0];
  *length = data_length;
  memcpy(data, buffer_ + PACKET_HEADER_BYTES, data_length);
  memmove(buffer_, buffer_ + total, held_ - total);
  held_ -= total;
  return Status::kPacket;
}

void PacketReader::Reset() {held_ = 0;}

// ---- FeedPacer

bool FeedPacer::Take(uint32_t now_ms, uint32_t * sequence)
{
  if (started_ && static_cast<uint32_t>(now_ms - last_ms_) < period_ms_) {return false;}
  started_ = true;
  last_ms_ = now_ms;
  *sequence = sequence_++;
  return true;
}

// ---- Board

Board::Board()
: controller_(LED_COMMAND_TIMEOUT_MS, COMMAND_TIMEOUT_MS) {}

void Board::Receive(const uint8_t * data, size_t length, uint32_t now_ms)
{
  const bool led_before = controller_.led();
  const bool peltier_before = controller_.peltier();
  while (length > 0 && !out_of_step_) {
    const size_t taken = reader_.Push(data, length);
    data += taken;
    length -= taken;
    uint8_t type = 0;
    uint8_t packet[PACKET_DATA_MAX_BYTES];
    size_t packet_length = 0;
    PacketReader::Status status = reader_.Next(&type, packet, &packet_length);
    while (status == PacketReader::Status::kPacket) {
      Handle(type, packet, packet_length, now_ms);
      status = reader_.Next(&type, packet, &packet_length);
    }
    if (status == PacketReader::Status::kBad) {out_of_step_ = true;}
  }
  if (controller_.led() != led_before || controller_.peltier() != peltier_before) {
    QueueState(kUnrequested);
  }
}

bool Board::Tick(uint32_t now_ms)
{
  const bool changed = controller_.Tick(now_ms);
  if (changed) {QueueState(kUnrequested);}
  return changed;
}

void Board::Connected()
{
  reader_.Reset();
  out_of_step_ = false;
  reply_count_ = 0;
  QueueState(kUnrequested);
}

size_t Board::TakePacket(uint8_t * out, size_t capacity)
{
  if (reply_count_ == 0 || capacity < PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES) {return 0;}
  const Reply reply = replies_[first_reply_];
  first_reply_ = (first_reply_ + 1) % REPLY_QUEUE_PACKETS;
  --reply_count_;
  out[0] = STATE_TYPE;
  out[1] = STATE_LENGTH;
  const uint8_t led_byte = reply.led ? 1 : 0;
  const uint8_t peltier_byte = reply.peltier ? 1 : 0;
  return PACKET_HEADER_BYTES + Wire::EncodeState(reply.token, led_byte, peltier_byte, out + 2);
}

void Board::Handle(uint8_t type, const uint8_t * data, size_t length, uint32_t now_ms)
{
  if (type == RELAY_COMMAND_TYPE) {
    RelayCommand command;
    // A command that is wrong in length or value changes nothing, and is answered
    // with the state the board really holds.
    if (!Wire::DecodeRelayCommand(data, length, &command) ||
      !controller_.Apply(command, now_ms))
    {
      QueueState(kUnrequested);
    }
  } else if (type == STATE_REQUEST_TYPE) {
    uint8_t token = 0;
    if (Wire::DecodeStateRequest(data, length, &token)) {QueueState(token);}
  }
  // Any other type is ignored, so that a newer ROS side can add messages.
}

void Board::QueueState(uint8_t token)
{
  if (reply_count_ == REPLY_QUEUE_PACKETS) {return;}  // the client reads too slowly: drop it
  const size_t slot = (first_reply_ + reply_count_) % REPLY_QUEUE_PACKETS;
  replies_[slot] = Reply{token, controller_.led(), controller_.peltier()};
  ++reply_count_;
}

}  // namespace biobox
