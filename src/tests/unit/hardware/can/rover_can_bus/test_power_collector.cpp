// PowerCollector: the Pi's supply and temperature from its firmware.
#include <gtest/gtest.h>

#include <cstdint>
#include <sstream>
#include <string>

#include "fakes/fake_machine.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/power_collector.hpp"

namespace
{

using fakes::FakeFiles;
using fakes::FakeRunner;
using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::PowerCollector;
using rover_can_bus::supervisor::SystemReading;

const char kFirmware[] = "/sys/devices/platform/soc/soc:firmware/get_throttled";
const char kThermal[] = "/sys/class/thermal/thermal_zone0/temp";

SystemReading power(const std::string & throttled = "0x0", const std::string & temp = "52.1")
{
  FakeRunner runner;
  runner.answer("vcgencmd get_throttled", 0, "throttled=" + throttled + "\n");
  runner.answer("vcgencmd measure_temp", 0, "temp=" + temp + "'C\n");
  FakeFiles files;
  return PowerCollector(runner, files, 80.0, 3.0).collect();
}

std::string hex(int64_t value)
{
  std::ostringstream text;
  text << "0x" << std::hex << value;
  return text.str();
}

TEST(PowerCollector, a_clean_supply_is_ok_with_its_temperature)
{
  const SystemReading reading = power();
  EXPECT_FALSE(reading.under_voltage);
  const auto & report = reading.reports.at(0);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.values.text("power_throttled"), "0x0");
  EXPECT_EQ(report.values.text("power_under_voltage_now"), "false");
  EXPECT_EQ(report.values.text("soc_temperature"), "52.1");
}

TEST(PowerCollector, under_voltage_now_is_an_error)
{
  const SystemReading reading = power("0x50005");
  const auto & report = reading.reports.at(0);
  EXPECT_TRUE(reading.under_voltage);
  EXPECT_EQ(report.level, Level::kError);
  EXPECT_NE(report.text.find("under-voltage now"), std::string::npos);
  EXPECT_EQ(report.values.text("power_under_voltage_now"), "true");
  EXPECT_EQ(report.values.text("power_under_voltage_since_boot"), "true");
  EXPECT_EQ(report.values.text("power_throttled_now"), "true");
}

TEST(PowerCollector, an_under_voltage_since_boot_is_a_warning_and_still_a_finding)
{
  const SystemReading reading = power("0x50000");
  EXPECT_TRUE(reading.under_voltage);
  EXPECT_EQ(reading.reports.at(0).level, Level::kWarn);
  EXPECT_EQ(reading.reports.at(0).text.rfind("under-voltage since boot", 0), 0u);
}

TEST(PowerCollector, the_other_bits)
{
  struct Case
  {
    int64_t bits;
    std::string key;
    std::string words;
  };
  const Case cases[] = {
    {0x2, "power_frequency_capped_now", "frequency capped now"},
    {0x8, "power_soft_temperature_limit_now", "soft temperature limit now"},
    {0x20000, "power_frequency_capped_since_boot", "frequency was capped since boot"},
    {0x80000, "power_soft_temperature_limit_since_boot", "soft temperature limit since boot"},
  };
  for (const Case & each : cases) {
    const auto collected = power(hex(each.bits));
    const auto & report = collected.reports.at(0);
    EXPECT_EQ(report.values.text(each.key), "true") << each.key;
    EXPECT_NE(report.text.find(each.words), std::string::npos) << each.words;
  }
}

TEST(PowerCollector, a_hot_soc_is_a_warning)
{
  const auto collected = power("0x0", "83.4");
  const auto & report = collected.reports.at(0);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text, "soc temperature 83.4 C, warn at 80 C");
}

TEST(PowerCollector, the_firmware_file_and_thermal_zone_stand_in_without_vcgencmd)
{
  FakeRunner runner;
  FakeFiles files;
  files.files[kFirmware] = "327685\n";
  files.files[kThermal] = "61250\n";
  const SystemReading reading = PowerCollector(runner, files, 80.0, 3.0).collect();
  EXPECT_TRUE(reading.under_voltage);
  EXPECT_EQ(reading.reports.at(0).values.text("soc_temperature"), "61.2");
}

TEST(PowerCollector, a_machine_that_is_no_pi_is_not_available)
{
  FakeRunner runner;
  FakeFiles files;
  const SystemReading reading = PowerCollector(runner, files, 80.0, 3.0).collect();
  EXPECT_FALSE(reading.under_voltage);
  const auto & report = reading.reports.at(0);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(
    report.values.text("power"),
    "n/a (no vcgencmd and no firmware file: not a Raspberry Pi)");
}

}  // namespace
