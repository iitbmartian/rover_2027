// EventLog: the ring of the last driver events.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rover_can_bus/can_bus/report/event_log.hpp"

namespace
{

using rover_can_bus::EventLog;
using rover_can_bus::LoggedEvent;

std::vector<std::string> texts(const EventLog & log)
{
  std::vector<std::string> out;
  for (const LoggedEvent & event : log.recent()) {
    out.push_back(event.text);
  }
  return out;
}

}  // namespace

TEST(EventLog, KeepsTheNewestEventsOldestFirst)
{
  EventLog log(3);
  for (const char * text : {"a", "b", "c", "d"}) {
    log.add(text, 1);
  }
  EXPECT_EQ(texts(log), (std::vector<std::string>{"b", "c", "d"}));
}

TEST(EventLog, ARepeatOfTheNewestEventCountsUpAndTakesOneSlot)
{
  EventLog log(3);
  log.add("refused fr: wrong length", 10);
  log.add("refused fr: wrong length", 20);
  log.add("refused fr: wrong length", 30);
  const auto events = log.recent();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].times, 3u);
  EXPECT_EQ(events[0].time_ns, 30);
  log.add("bus lost", 40);
  log.add("refused fr: wrong length", 50);  // not the newest any more
  EXPECT_EQ(log.recent().size(), 3u);
}

TEST(EventLog, ASmallerCapacityDropsTheOldest)
{
  EventLog log(4);
  for (const char * text : {"a", "b", "c", "d"}) {
    log.add(text, 1);
  }
  log.set_capacity(2);
  EXPECT_EQ(texts(log), (std::vector<std::string>{"c", "d"}));
  log.add("e", 2);
  EXPECT_EQ(texts(log), (std::vector<std::string>{"d", "e"}));
}

TEST(EventLog, BusOffIsToldWhenItChangesOnly)
{
  EventLog log(5);
  log.note_bus_off(false, 1);
  log.note_bus_off(true, 2);
  log.note_bus_off(true, 3);
  log.note_bus_off(false, 4);
  EXPECT_EQ(texts(log), (std::vector<std::string>{"bus off", "bus off cleared"}));
}

TEST(EventLog, AnEmptyLogGivesNothing)
{
  const EventLog log(5);
  EXPECT_TRUE(log.recent().empty());
}
