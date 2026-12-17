#include <gtest/gtest.h>

#include <thread>

#include "rover_can_bus/can_bus/threads/histogram.hpp"

using rover_can_bus::Log2Histogram;

TEST(Histogram, EmptyIsZero)
{
  Log2Histogram h;
  EXPECT_EQ(h.count(), 0u);
  EXPECT_EQ(h.max(), 0u);
  EXPECT_EQ(h.percentile(0.5), 0u);
  EXPECT_EQ(h.percentile(0.999), 0u);
}

TEST(Histogram, SingleValueIsCappedByMax)
{
  Log2Histogram h;
  h.record(1000);  // bucket 2^9..2^10-1, top 1023 is above the value
  EXPECT_EQ(h.count(), 1u);
  EXPECT_EQ(h.max(), 1000u);
  EXPECT_EQ(h.percentile(0.5), 1000u);
  EXPECT_EQ(h.percentile(1.0), 1000u);
}

TEST(Histogram, PercentilesWithinOneBucket)
{
  Log2Histogram h;
  for (int i = 0; i < 990; ++i) {  // bucket top 127
    h.record(100);
  }
  for (int i = 0; i < 9; ++i) {  // bucket top 16383
    h.record(10000);
  }
  h.record(5000000);                                  // the worst
  EXPECT_EQ(h.count(), 1000u);
  EXPECT_EQ(h.percentile(0.5), 127u);
  EXPECT_EQ(h.percentile(0.99), 127u);
  EXPECT_EQ(h.percentile(0.995), 16383u);
  EXPECT_EQ(h.percentile(0.999), 16383u);
  EXPECT_EQ(h.percentile(1.0), 5000000u);
  EXPECT_EQ(h.max(), 5000000u);
}

TEST(Histogram, ZeroAndHugeValues)
{
  Log2Histogram h;
  h.record(0);
  h.record(UINT64_MAX);
  EXPECT_EQ(h.count(), 2u);
  EXPECT_EQ(h.percentile(0.5), 0u);
  EXPECT_EQ(h.percentile(1.0), UINT64_MAX);
}

TEST(Histogram, ReaderSeesWhileWriterRecords)
{
  Log2Histogram h;
  std::thread writer([&h] {
      for (uint64_t i = 1; i <= 100000; ++i) {
        h.record(i);
      }
    });
  uint64_t last = 0;
  for (int i = 0; i < 1000; ++i) {
    const uint64_t c = h.count();
    EXPECT_GE(c, last);
    last = c;
    EXPECT_LE(h.percentile(0.5), 100000u);
  }
  writer.join();
  EXPECT_EQ(h.count(), 100000u);
  EXPECT_EQ(h.max(), 100000u);
}
