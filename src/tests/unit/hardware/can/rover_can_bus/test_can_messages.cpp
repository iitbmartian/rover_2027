// StatusArray and StatusRows: the rows of can/status survive the message.
#include <gtest/gtest.h>

#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rover_can_bus/can_supervisor/status/status_message.hpp"

namespace
{

using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::Row;
using rover_can_bus::supervisor::StatusArray;
using rover_can_bus::supervisor::StatusRows;
using rover_can_bus::supervisor::Values;

TEST(CanMessages, rows_come_back_as_they_went)
{
  const std::vector<Row> rows{
    {"can_supervisor: bus can0", Level::kWarn, "driver inactive", Values{{"driver", "inactive"}},
      "can0"},
    {"can_supervisor: overall", Level::kError, "can0: bus off", Values{{"buses", "1"}}, ""},
    {"can_supervisor: system", Level::kOk, "ok", Values{}, ""},
  };
  const auto array = StatusArray::of(rows, builtin_interfaces::msg::Time());
  EXPECT_EQ(StatusRows::of(array), rows);
}

}  // namespace
