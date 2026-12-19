#include <gtest/gtest.h>

#include <functional>
#include <stdexcept>
#include <string>

#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"

using rover_can_bus::parse_cpu_list;

namespace
{

void expect_names(const std::function<void()> & call, const std::string & parameter)
{
  try {
    call();
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_EQ(std::string(error.what()).rfind(parameter + ":", 0), 0u) << error.what();
  }
}

TEST(CpuList, EmptyMeansNoPinning)
{
  EXPECT_TRUE(parse_cpu_list("rx_cpus", {}, 4).empty());
}

TEST(CpuList, KeepsTheOrderGiven)
{
  EXPECT_EQ(parse_cpu_list("rx_cpus", {2, 0, 3}, 4), (std::vector<int>{2, 0, 3}));
}

TEST(CpuList, RefusesNegativeAndTooBigAndNamesTheParameter)
{
  expect_names([] {parse_cpu_list("rx_cpus", {-1}, 4);}, "rx_cpus");
  expect_names([] {parse_cpu_list("tx_cpus", {4}, 4);}, "tx_cpus");
  expect_names([] {parse_cpu_list("tx_cpus", {1, 99}, 4);}, "tx_cpus");
}

TEST(CpuList, RefusesADuplicate)
{
  expect_names([] {parse_cpu_list("rx_cpus", {1, 2, 1}, 4);}, "rx_cpus");
}

TEST(CpuList, DefaultCountIsThisMachine)
{
  EXPECT_GE(rover_can_bus::cpu_count(), 1);
  EXPECT_NO_THROW(parse_cpu_list("rx_cpus", {0}));
  EXPECT_THROW(parse_cpu_list("rx_cpus", {rover_can_bus::cpu_count()}), std::invalid_argument);
}

TEST(CpuList, TextIsCommaSeparated)
{
  EXPECT_EQ(rover_can_bus::cpu_list_text({}), "");
  EXPECT_EQ(rover_can_bus::cpu_list_text({1, 2}), "1,2");
}

TEST(Affinity, PinsTheCallingThread)
{
  const auto before = rover_can_bus::thread_affinity();
  ASSERT_FALSE(before.empty());
  ASSERT_TRUE(rover_can_bus::set_thread_affinity({before.front()}));
  EXPECT_EQ(rover_can_bus::thread_affinity(), (std::vector<int>{before.front()}));
  ASSERT_TRUE(rover_can_bus::set_thread_affinity(before));  // back as it was
}

TEST(Affinity, RefusesACpuThatIsNotThere)
{
  EXPECT_FALSE(rover_can_bus::set_thread_affinity({rover_can_bus::cpu_count() + 1000}));
}

}  // namespace
