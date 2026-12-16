// ConfigFiles: the blocks of a parameter file that apply to a node, for the command line tools.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string>

#include "rover_can_bus/can_tools/config_files.hpp"

namespace
{

namespace fs = std::filesystem;
using rover_can_bus::ConfigFiles;

class ConfigFilesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    folder_ = fs::path(testing::TempDir()) / "config_files";
    fs::remove_all(folder_);
    fs::create_directories(folder_ / "can");
    write(
      "can/names.yaml",
      "/**:\n  ros__parameters:\n    rx_topic: can/{device}/rx\n"
      "can_supervisor:\n  ros__parameters:\n    status_topic: can/status\n"
      "other:\n  ros__parameters:\n    unrelated: 1\n");
    write("can/supervisor.yaml", "can_supervisor:\n  ros__parameters:\n    period: 0.5\n");
    write("can/two.yaml", "a:\n  ros__parameters:\n    x: 1\nb:\n  ros__parameters:\n    y: 2\n");
  }

  void write(const std::string & relative, const std::string & text) const
  {
    std::ofstream(folder_ / relative) << text;
  }

  fs::path folder_;
};

TEST_F(ConfigFilesTest, the_one_block_of_a_settings_file_names_its_node)
{
  EXPECT_EQ(ConfigFiles(folder_.string()).node_of("can/supervisor.yaml"), "can_supervisor");
}

TEST_F(ConfigFilesTest, a_file_of_several_blocks_has_no_one_node)
{
  EXPECT_THROW(ConfigFiles(folder_.string()).node_of("can/two.yaml"), std::runtime_error);
}

TEST_F(ConfigFilesTest, a_node_takes_its_own_block_and_the_wildcard_block)
{
  const auto found = ConfigFiles(folder_.string()).parameters("can/names.yaml", "can_supervisor");
  std::set<std::string> names;
  for (const auto & parameter : found) {
    names.insert(parameter.get_name());
  }
  EXPECT_EQ(names, (std::set<std::string>{"rx_topic", "status_topic"}));
}

TEST_F(ConfigFilesTest, only_the_names_asked_for_are_taken)
{
  const auto found = ConfigFiles(folder_.string()).parameters(
    "can/names.yaml", "can_supervisor", {"status_topic"});
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found.front().as_string(), "can/status");
}

TEST_F(ConfigFilesTest, a_missing_file_is_named_in_the_error)
{
  try {
    ConfigFiles(folder_.string()).path("can/none.yaml");
    FAIL() << "no error";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("none.yaml"), std::string::npos);
  }
}

}  // namespace
