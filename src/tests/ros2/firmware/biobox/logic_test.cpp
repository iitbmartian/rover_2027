// Time-driven tests of biobox_logic.cpp: timeouts, packets cut from a stream, the feed pace.
// test_logic.py builds and runs it. Prints "all tests passed" on success.
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "biobox_logic.h"

using biobox::Board;
using biobox::Controller;
using biobox::FeedPacer;
using biobox::PacketReader;
using biobox::RelayCommand;
using biobox::Wire;

static int failures = 0;

#define CHECK(condition)                                  \
  do {                                                    \
    if (!(condition)) {                                   \
      printf("FAIL line %d: %s\n", __LINE__, #condition); \
      ++failures;                                         \
    }                                                     \
  } while (0)

static void Send(Board* board, uint8_t type, const uint8_t* data, uint8_t length, uint32_t now) {
  uint8_t packet[PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES + 1];
  packet[0] = type;
  packet[1] = length;
  memcpy(packet + 2, data, length);
  board->Receive(packet, 2u + length, now);
}

static void Command(Board* board, uint8_t led, uint8_t peltier, uint32_t now) {
  const uint8_t data[] = {led, peltier};
  Send(board, RELAY_COMMAND_TYPE, data, sizeof(data), now);
}

static bool Take(Board* board, uint8_t* token, uint8_t* led, uint8_t* peltier) {
  uint8_t packet[PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES];
  if (board->TakePacket(packet, sizeof(packet)) == 0) return false;
  CHECK(packet[0] == STATE_TYPE && packet[1] == STATE_LENGTH);
  *token = packet[2];
  *led = packet[3];
  *peltier = packet[4];
  return true;
}

static size_t Waiting(Board* board) {
  uint8_t packet[PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES];
  size_t count = 0;
  while (board->TakePacket(packet, sizeof(packet)) != 0) ++count;
  return count;
}

static void TestStartsOff() {
  Controller c(0, 10000);
  CHECK(!c.led() && !c.peltier());
  Board board;
  CHECK(!board.led() && !board.peltier());
  CHECK(Waiting(&board) == 0);
}

static void TestCommandsAndValues() {
  Controller c(0, 10000);
  CHECK(c.Apply(RelayCommand{1, 0}, 0));
  CHECK(c.led() && !c.peltier());
  CHECK(c.Apply(RelayCommand{0, 1}, 0));
  CHECK(!c.led() && c.peltier());
  // Any value but 0 and 1 changes nothing, even when the other value is good.
  CHECK(!c.Apply(RelayCommand{1, 2}, 0));
  CHECK(!c.Apply(RelayCommand{255, 0}, 0));
  CHECK(!c.led() && c.peltier());
}

static void TestPeltierTimeout() {
  Controller c(0, 10000);
  c.Apply(RelayCommand{1, 1}, 1000);
  CHECK(!c.Tick(10999));
  CHECK(c.peltier());
  CHECK(c.Tick(11000));
  CHECK(!c.peltier());
  CHECK(c.led());  // the LED has no timeout
  CHECK(!c.Tick(1000000));
}

static void TestRepeatedCommandKeepsPeltierOn() {
  Controller c(0, 10000);
  for (uint32_t t = 0; t <= 60000; t += 2500) {
    c.Apply(RelayCommand{0, 1}, t);
    c.Tick(t);
    CHECK(c.peltier());
  }
  CHECK(c.Tick(60000 + 10000));
  CHECK(!c.peltier());
}

static void TestLedTimeoutWhenSet() {
  Controller c(500, 0);
  c.Apply(RelayCommand{1, 1}, 0);
  CHECK(c.Tick(500));
  CHECK(!c.led());
  CHECK(c.peltier());  // a Peltier timeout of 0 means none
}

static void TestTimeoutAcrossClockWrap() {
  Controller c(0, 10000);
  const uint32_t near_wrap = 0xFFFFFFFFu - 4000u;
  c.Apply(RelayCommand{0, 1}, near_wrap);
  CHECK(!c.Tick(near_wrap + 9000u));  // the counter has wrapped, 9 s have passed
  CHECK(c.Tick(near_wrap + 10000u));
}

static void TestOffCommandSwitchesAtOnce() {
  Controller c(0, 10000);
  c.Apply(RelayCommand{0, 1}, 0);
  c.Apply(RelayCommand{0, 0}, 1);
  CHECK(!c.peltier());
}

static void TestPacketsFromAStream() {
  PacketReader r;
  uint8_t type = 0;
  uint8_t data[PACKET_DATA_MAX_BYTES];
  size_t length = 0;
  const uint8_t stream[] = {1, 2, 1, 1, 2, 1, 9, 77};  // a command, then half... a request
  CHECK(r.Push(stream, 3) == 3);  // one byte short of the command
  CHECK(r.Next(&type, data, &length) == PacketReader::Status::kNone);
  CHECK(r.Push(stream + 3, 5) == 5);
  CHECK(r.Next(&type, data, &length) == PacketReader::Status::kPacket);
  CHECK(type == 1 && length == 2 && data[0] == 1 && data[1] == 1);
  CHECK(r.Next(&type, data, &length) == PacketReader::Status::kPacket);
  CHECK(type == 2 && length == 1 && data[0] == 9);  // 77 is the start of the next packet
  CHECK(r.Next(&type, data, &length) == PacketReader::Status::kNone);
  const uint8_t too_long[] = {1, PACKET_DATA_MAX_BYTES + 1};
  r.Reset();
  r.Push(too_long, sizeof(too_long));
  CHECK(r.Next(&type, data, &length) == PacketReader::Status::kBad);
}

static void TestReaderTakesNoMoreThanItHolds() {
  PacketReader r;
  uint8_t big[PACKET_BUFFER_BYTES + 10] = {};
  CHECK(r.Push(big, sizeof(big)) == PACKET_BUFFER_BYTES);
}

static void TestBoardAnswersARequest() {
  Board board;
  const uint8_t token[] = {42};
  Send(&board, STATE_REQUEST_TYPE, token, 1, 0);
  uint8_t t, led, peltier;
  CHECK(Take(&board, &t, &led, &peltier));
  CHECK(t == 42 && led == 0 && peltier == 0);
  CHECK(!Take(&board, &t, &led, &peltier));
}

static void TestStateIsSentWhenAnOutputChanges() {
  Board board;
  uint8_t t, led, peltier;
  Command(&board, 1, 1, 0);
  CHECK(Take(&board, &t, &led, &peltier));
  CHECK(t == 0 && led == 1 && peltier == 1);
  Command(&board, 1, 1, 100);  // nothing changed: no reply
  CHECK(Waiting(&board) == 0);
  board.Tick(10100);  // the Peltier times out
  CHECK(!board.peltier());
  CHECK(Take(&board, &t, &led, &peltier));
  CHECK(t == 0 && led == 1 && peltier == 0);
}

static void TestBadCommandsChangeNothingAndAreAnswered() {
  Board board;
  uint8_t t, led, peltier;
  Command(&board, 1, 0, 0);
  Waiting(&board);
  Command(&board, 1, 5, 10);  // a value that is not 0 or 1
  CHECK(board.led() && !board.peltier());
  CHECK(Take(&board, &t, &led, &peltier));
  CHECK(led == 1 && peltier == 0);
  const uint8_t one[] = {1};
  Send(&board, RELAY_COMMAND_TYPE, one, 1, 20);  // a wrong length
  CHECK(board.led() && !board.peltier());
  CHECK(Take(&board, &t, &led, &peltier));
}

static void TestUnknownTypeIsIgnored() {
  Board board;
  const uint8_t data[] = {1, 1};
  Send(&board, 99, data, 2, 0);
  CHECK(!board.led() && !board.peltier());
  CHECK(Waiting(&board) == 0);
  CHECK(!board.out_of_step());
}

static void TestTwoPacketsInOneRead() {
  Board board;
  const uint8_t both[] = {RELAY_COMMAND_TYPE, 2, 1, 0, STATE_REQUEST_TYPE, 1, 3};
  board.Receive(both, sizeof(both), 0);
  uint8_t t, led, peltier;
  CHECK(Take(&board, &t, &led, &peltier));  // the request, which sees the new state
  CHECK(t == 3 && led == 1);
  CHECK(Take(&board, &t, &led, &peltier));  // then the change
  CHECK(t == 0 && led == 1);
}

static void TestALongReadIsCutIntoPackets() {
  Board board;
  uint8_t stream[200];
  size_t at = 0;
  for (int i = 0; i < 40; ++i) {  // 40 requests of 3 bytes, more than the reader holds
    stream[at++] = STATE_REQUEST_TYPE;
    stream[at++] = 1;
    stream[at++] = static_cast<uint8_t>(i);
  }
  board.Receive(stream, at, 0);
  CHECK(!board.out_of_step());
  CHECK(Waiting(&board) == REPLY_QUEUE_PACKETS);  // the rest were dropped, none crashed
}

static void TestOutOfStepAndRecovery() {
  Board board;
  const uint8_t garbage[] = {1, 200, 0, 0};
  board.Receive(garbage, sizeof(garbage), 0);
  CHECK(board.out_of_step());
  board.Connected();
  CHECK(!board.out_of_step());
  uint8_t t, led, peltier;
  CHECK(Take(&board, &t, &led, &peltier));  // a new client gets the state at once
  Command(&board, 1, 0, 10);
  CHECK(board.led());
}

static void TestHeaderWords() {
  uint8_t out[FEED_HEADER_BYTES];
  CHECK(Wire::EncodeFeedHeader(0x01020304u, 5, 6, out) == FEED_HEADER_BYTES);
  CHECK(out[0] == FEED_TYPE);
  CHECK(out[1] == 4 && out[2] == 3 && out[3] == 2 && out[4] == 1);  // little endian
  CHECK(out[5] == 5 && out[9] == 6);
}

static void TestFeedPace() {
  FeedPacer p(200);
  uint32_t n = 99;
  CHECK(p.Take(1000, &n) && n == 0);
  CHECK(!p.Take(1199, &n));
  CHECK(p.Take(1200, &n) && n == 1);
  CHECK(p.Take(1900, &n) && n == 2);  // a slow frame: one frame, then the pace resumes
  CHECK(!p.Take(1950, &n));
  CHECK(p.Take(2100, &n) && n == 3);
}

int main() {
  TestStartsOff();
  TestCommandsAndValues();
  TestPeltierTimeout();
  TestRepeatedCommandKeepsPeltierOn();
  TestLedTimeoutWhenSet();
  TestTimeoutAcrossClockWrap();
  TestOffCommandSwitchesAtOnce();
  TestPacketsFromAStream();
  TestReaderTakesNoMoreThanItHolds();
  TestBoardAnswersARequest();
  TestStateIsSentWhenAnOutputChanges();
  TestBadCommandsChangeNothingAndAreAnswered();
  TestUnknownTypeIsIgnored();
  TestTwoPacketsInOneRead();
  TestALongReadIsCutIntoPackets();
  TestOutOfStepAndRecovery();
  TestHeaderWords();
  TestFeedPace();
  if (failures == 0) printf("all tests passed\n");
  return failures == 0 ? 0 : 1;
}
