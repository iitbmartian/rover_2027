// Levels and the Report built from findings.
#include "rover_can_bus/can_supervisor/status/readings.hpp"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

const char * level_name(Level level)
{
  switch (level) {
    case Level::kOk:
      return "ok";
    case Level::kWarn:
      return "warn";
    default:
      return "error";
  }
}

Level worst(const std::vector<Level> & levels)
{
  Level found = Level::kOk;
  for (const Level level : levels) {
    found = std::max(found, level);
  }
  return found;
}

Report Report::of(const std::vector<Finding> & findings, Values values)
{
  std::vector<Level> levels;
  std::vector<std::string> texts;
  for (const Finding & finding : findings) {
    levels.push_back(finding.level);
    texts.push_back(finding.text);
  }
  return Report{worst(levels), join(texts, "; "), std::move(values)};
}

bool Row::operator==(const Row & other) const
{
  const bool same_text = name == other.name && message == other.message;
  const bool same_rest = level == other.level && hardware_id == other.hardware_id;
  return same_text && same_rest && values == other.values;
}

}  // namespace rover_can_bus::supervisor
