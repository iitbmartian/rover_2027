// PowerCollector: the throttled bits of the Pi firmware and the SoC temperature.
#include "rover_can_bus/can_supervisor/collectors/machine/power_collector.hpp"

#include <cctype>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

struct ThrottleBit
{
  int bit;
  const char * key;
  const char * words;  ///< said while it is set
};

constexpr ThrottleBit kBits[] = {
  {0, "under_voltage_now", "under-voltage now"},
  {1, "frequency_capped_now", "frequency capped now"},
  {2, "throttled_now", "throttled now"},
  {3, "soft_temperature_limit_now", "soft temperature limit now"},
  {16, "under_voltage_since_boot", "under-voltage since boot"},
  {17, "frequency_capped_since_boot", "frequency was capped since boot"},
  {18, "throttled_since_boot", "throttled since boot"},
  {19, "soft_temperature_limit_since_boot", "soft temperature limit since boot"},
};
constexpr int64_t kUnderVoltage = (1 << 0) | (1 << 16);  // now or since boot
constexpr char kFirmwareFile[] = "/sys/devices/platform/soc/soc:firmware/get_throttled";
constexpr char kThermalFile[] = "/sys/class/thermal/thermal_zone0/temp";
constexpr char kNotAPi[] = "n/a (no vcgencmd and no firmware file: not a Raspberry Pi)";

// A whole number written as Python's int(text, 0) reads it: 0x1f, 0o17, 0b101 or 31.
std::optional<int64_t> whole_number(const std::string & given)
{
  const std::string text = trimmed(given);
  std::size_t at = text.empty() || (text[0] != '-' && text[0] != '+') ? 0 : 1;
  int base = 10;
  const bool zero_first = text.size() > at + 1 && text[at] == '0';
  if (zero_first && std::strchr("xXoObB", text[at + 1]) != nullptr) {
    const char kind = static_cast<char>(std::tolower(text[at + 1]));
    base = kind == 'x' ? 16 : (kind == 'o' ? 8 : 2);
    at += 2;
  } else if (zero_first && text.find_first_not_of('0', at) != std::string::npos) {
    return std::nullopt;  // a decimal with a leading zero
  }
  const std::string digits = text.substr(at);
  if (digits.empty() || digits[0] == '-' || digits[0] == '+') {
    return std::nullopt;
  }
  char * end = nullptr;
  const int64_t value = std::strtoll(digits.c_str(), &end, base);
  if (end == nullptr || *end != '\0') {
    return std::nullopt;
  }
  return text[0] == '-' ? -value : value;
}

// A number written as Python's float(text) reads it.
std::optional<double> real_number(const std::string & given)
{
  const std::string text = trimmed(given);
  if (text.empty() || text.find_first_of("xX") != std::string::npos) {
    return std::nullopt;
  }
  char * end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == nullptr || *end != '\0') {
    return std::nullopt;
  }
  return value;
}

std::string hex_text(int64_t value)
{
  std::ostringstream text;
  text << (value < 0 ? "-0x" : "0x") << std::hex << (value < 0 ? -value : value);
  return text.str();
}

// A whole number in base 10, leading zeros allowed, as Python's int(text) reads it.
std::optional<int64_t> decimal_number(const std::string & given)
{
  const std::string text = trimmed(given);
  char * end = nullptr;
  const int64_t value = std::strtoll(text.c_str(), &end, 10);
  if (text.empty() || end == nullptr || *end != '\0') {
    return std::nullopt;
  }
  return value;
}

// The part after the last "=": "throttled=0x0" gives "0x0".
std::string after_equals(const std::string & text)
{
  return split(trimmed(text), "=").back();
}

}  // namespace

PowerCollector::PowerCollector(
  CommandRunner & runner, DiskFiles & files, double temperature_warn, double timeout)
: runner_(runner), files_(files), temperature_warn_(temperature_warn), timeout_(timeout)
{
}

SystemReading PowerCollector::collect()
{
  const std::optional<int64_t> flag_bits = flags();
  const std::optional<double> degrees = temperature();
  if (!flag_bits && !degrees) {
    return SystemReading{false, {Report{Level::kOk, "", Values{{"power", kNotAPi}}}}};
  }
  Values values;
  std::vector<Finding> findings;
  if (flag_bits) {
    decode(*flag_bits, values, findings);
  }
  if (degrees) {
    hot(*degrees, values, findings);
  }
  const bool under_voltage = flag_bits && (*flag_bits & kUnderVoltage) != 0;
  return SystemReading{under_voltage, {Report::of(findings, values)}};
}

void PowerCollector::decode(int64_t flags, Values & values, std::vector<Finding> & findings)
{
  values.set("power_throttled", hex_text(flags));
  for (const ThrottleBit & bit : kBits) {
    const bool on = ((flags >> bit.bit) & 1) != 0;
    values.set(std::string("power_") + bit.key, on ? "true" : "false");
    if (on) {
      findings.push_back({bit.bit == 0 ? Level::kError : Level::kWarn, bit.words});
    }
  }
}

void PowerCollector::hot(double temperature, Values & values, std::vector<Finding> & findings) const
{
  values.set("soc_temperature", fixed(temperature, 1));
  if (temperature < temperature_warn_) {
    return;
  }
  const std::string limit = " C, warn at " + general(temperature_warn_) + " C";
  findings.push_back({Level::kWarn, "soc temperature " + fixed(temperature, 1) + limit});
}

std::optional<int64_t> PowerCollector::flags()
{
  if (const auto text = answer("get_throttled")) {
    if (const auto value = whole_number(after_equals(*text))) {
      return value;
    }
  }
  if (const auto text = files_.read(kFirmwareFile)) {
    return whole_number(*text);
  }
  return std::nullopt;
}

std::optional<double> PowerCollector::temperature()
{
  if (const auto text = answer("measure_temp")) {
    if (const auto value = real_number(without_suffix(after_equals(*text), "'C"))) {
      return value;
    }
  }
  if (const auto text = files_.read(kThermalFile)) {
    if (const auto millidegrees = decimal_number(*text)) {
      return static_cast<double>(*millidegrees) / 1000.0;
    }
  }
  return std::nullopt;
}

std::optional<std::string> PowerCollector::answer(const std::string & question)
{
  const CommandResult result = runner_.run({"vcgencmd", question}, timeout_);
  if (!result.ran() || result.code != 0) {
    return std::nullopt;
  }
  return result.output;
}

}  // namespace rover_can_bus::supervisor
