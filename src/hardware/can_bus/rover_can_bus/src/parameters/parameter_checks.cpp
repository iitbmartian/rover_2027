#include "rover_can_bus/parameters/parameter_checks.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/parameter_value.hpp"

namespace rover_can_bus
{
namespace
{

constexpr char kDevice[] = "{device}";

}  // namespace

ParameterCheck ParameterChecks::above_zero(const std::string & name, double high)
{
  return [name, high](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
             return name + ": is not a number";
           }
           const double number = value.get<double>();
           if (!std::isfinite(number) || number <= 0.0 || number > high) {
             return name + ": " + std::to_string(number) + " is not above zero (and at most " +
                    std::to_string(high) + ")";
           }
           return "";
         };
}

ParameterCheck ParameterChecks::whole_number(const std::string & name, int64_t low, int64_t high)
{
  return [name, low, high](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
             return name + ": is not a whole number";
           }
           const int64_t number = value.get<int64_t>();
           if (number < low || number > high) {
             return name + ": " + std::to_string(number) + " is not in " + std::to_string(low) +
                    " to " + std::to_string(high);
           }
           return "";
         };
}

ParameterCheck ParameterChecks::number_between(const std::string & name, double low, double high)
{
  return [name, low, high](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
             return name + ": is not a number";
           }
           const double number = value.get<double>();
           if (!(number >= low && number <= high)) {
             return name + ": " + std::to_string(number) + " is not in " + std::to_string(low) +
                    " to " + std::to_string(high);
           }
           return "";
         };
}

ParameterCheck ParameterChecks::flag(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           return value.get_type() == rclcpp::ParameterType::PARAMETER_BOOL ?
                  "" : name + ": is not true or false";
         };
}

ParameterCheck ParameterChecks::text(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
             value.get<std::string>().empty())
           {
             return name + ": is not text, or is empty";
           }
           return "";
         };
}

ParameterCheck ParameterChecks::interface_name(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
             return name + ": is not text";
           }
           const std::string & text = value.get<std::string>();
           if (text.empty() || text.size() > 15) {
             return name + ": '" + text + "' is not an interface name";
           }
           return "";
         };
}

ParameterCheck ParameterChecks::device_pattern(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
             return name + ": is not text";
           }
           const std::string & text = value.get<std::string>();
           const auto at = text.find(kDevice);
           if (at == std::string::npos || text.find(kDevice, at + 1) != std::string::npos) {
             return name + ": '" + text + "' must contain " + kDevice + " once";
           }
           return "";
         };
}

ParameterCheck ParameterChecks::cpu_list(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
             return name + ": is not a list of whole numbers";
           }
           for (const int64_t cpu : value.get<std::vector<int64_t>>()) {
             if (cpu < 0) {
               return name + ": " + std::to_string(cpu) + " is below 0";
             }
           }
           return "";
         };
}

ParameterCheck ParameterChecks::topic_name(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
             return name + ": is not text";
           }
           const std::string & text = value.get<std::string>();
           const bool bad_char = std::any_of(
             text.begin(), text.end(), [](unsigned char c) {
               return !(std::isalnum(c) || c == '_' || c == '/' || c == '~');
             });
           if (text.empty() || bad_char || text.find("//") != std::string::npos ||
             text.back() == '/' || std::isdigit(static_cast<unsigned char>(text.front())))
           {
             return name + ": '" + text + "' is not a topic or service name";
           }
           return "";
         };
}

ParameterCheck ParameterChecks::one_of(const std::string & name, std::vector<std::string> words)
{
  return [name, words](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
             return name + ": is not text";
           }
           const std::string & text = value.get<std::string>();
           if (std::find(words.begin(), words.end(), text) != words.end()) {
             return "";
           }
           std::string list;
           for (const std::string & word : words) {
             list += (list.empty() ? "" : ", ") + word;
           }
           return name + ": '" + text + "' is not one of " + list;
         };
}

ParameterCheck ParameterChecks::names_in(const std::string & name, std::vector<std::string> known)
{
  return [name, known](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
             return name + ": is not a list of text";
           }
           for (const std::string & item : value.get<std::vector<std::string>>()) {
             if (!item.empty() && std::find(known.begin(), known.end(), item) == known.end()) {
               return name + ": unknown board " + item;
             }
           }
           return "";
         };
}

ParameterCheck ParameterChecks::any()
{
  return [](const rclcpp::ParameterValue &) -> std::string {return "";};
}

void ParameterChecks::check_set(
  const rclcpp::node_interfaces::NodeParametersInterface & parameters,
  const std::vector<ParameterEntry> & entries)
{
  for (const ParameterEntry & entry : entries) {
    rclcpp::Parameter current;
    if (!parameters.get_parameter(entry.name, current)) {
      continue;  // declared without a value: the reader of the node names it
    }
    const std::string why = entry.check(current.get_parameter_value());
    if (!why.empty()) {
      throw std::invalid_argument(why);
    }
  }
}

}  // namespace rover_can_bus
