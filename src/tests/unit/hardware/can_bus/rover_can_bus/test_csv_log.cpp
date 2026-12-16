#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "rover_can_bus/can_manager/report/csv_log.hpp"

namespace
{

namespace fs = std::filesystem;
using rover_can_bus::CsvLog;

std::string text_of(const fs::path & path)
{
  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}

class Folder : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char name[] = "/tmp/rover_can_log_XXXXXX";
    ASSERT_NE(mkdtemp(name), nullptr);
    root = name;
  }
  void TearDown() override {fs::remove_all(root);}
  fs::path root;
};

TEST(CsvLine, QuotesWhereNeeded)
{
  EXPECT_EQ(rover_can_bus::csv_line({"a", "b,c", "say \"x\"", "two\nlines", ""}),
    "a,\"b,c\",\"say \"\"x\"\"\",\"two lines\",\n");
}

TEST(UtcText, HasMilliseconds)
{
  EXPECT_EQ(rover_can_bus::utc_text(1500000000123456789), "2017-07-14T02:40:00.123Z");
}

TEST_F(Folder, WritesAHeaderOnceAndAppends)
{
  const auto folder = (root / "deep" / "er").string();
  for (int i = 0; i < 2; ++i) {
    CsvLog log(folder, "log", {"a", "b"}, 4096, 3);
    EXPECT_TRUE(log.write({"1", std::to_string(i)}));
  }
  EXPECT_EQ(text_of(root / "deep" / "er" / "log.csv"), "a,b\n1,0\n1,1\n");
}

TEST_F(Folder, RotatesAtTheLimitAndKeepsOnlySomeFiles)
{
  CsvLog log(root.string(), "log", {"row"}, 1024, 3);
  const std::string filler(99, 'x');
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(log.write({std::to_string(1000 + i) + filler.substr(4)}));
  }
  log.flush();
  std::size_t files = 0;
  for (const auto & entry : fs::directory_iterator(root)) {
    ++files;
    EXPECT_LE(fs::file_size(entry.path()), 1024u);
    EXPECT_EQ(text_of(entry.path()).rfind("row\n", 0), 0u);
  }
  EXPECT_EQ(files, 3u);
  EXPECT_NE(text_of(root / "log.csv").find("1099"), std::string::npos);  // the newest
  EXPECT_EQ(text_of(root / "log.2.csv").find("1000"), std::string::npos);  // the oldest are gone
}

TEST_F(Folder, OneFileOnlyStartsOver)
{
  CsvLog log(root.string(), "log", {"row"}, 1024, 1);
  for (int i = 0; i < 50; ++i) {
    ASSERT_TRUE(log.write({std::string(100, 'x')}));
  }
  log.flush();
  EXPECT_LE(fs::file_size(root / "log.csv"), 1024u);
  EXPECT_FALSE(fs::exists(root / "log.1.csv"));
}

TEST_F(Folder, SaysWhyItCannotWriteAndTriesAgain)
{
  const auto blocked = root / "file";
  std::ofstream(blocked) << "in the way";
  CsvLog log(blocked.string(), "log", {"row"}, 1024, 2);
  EXPECT_FALSE(log.write({"1"}));
  EXPECT_NE(log.error().find("cannot open"), std::string::npos);
  fs::remove(blocked);
  EXPECT_TRUE(log.write({"2"}));
}

TEST_F(Folder, BadLimitsAreRefused)
{
  EXPECT_THROW(CsvLog(root.string(), "log", {"a"}, 10, 2), std::invalid_argument);
  EXPECT_THROW(CsvLog(root.string(), "log", {"a"}, 4096, 0), std::invalid_argument);
}

}  // namespace
