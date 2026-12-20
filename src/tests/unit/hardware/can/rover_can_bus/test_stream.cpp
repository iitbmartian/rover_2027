#include "gtest/gtest.h"
#include "rover_can_bus/codec/stream.hpp"

using rover_can_bus::codec::Stream;

TEST(Stream, NeedsTwoReadingsCloseTogether)
{
  Stream stream(0.5);
  EXPECT_FALSE(stream.running(0.0));
  stream.reading(1.0);
  EXPECT_FALSE(stream.running(1.0));  // one frame: may be the answer to a sensor check
  stream.reading(1.05);
  EXPECT_TRUE(stream.running(1.5));
  EXPECT_FALSE(stream.running(1.6));
  stream.reading(3.0);
  EXPECT_FALSE(stream.running(3.0));
  stream.reading(3.05);
  EXPECT_TRUE(stream.running(3.05));
}
