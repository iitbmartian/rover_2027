// Values: key and text pairs in the order of their first setting.
#include "rover_can_bus/can_supervisor/status/values.hpp"

#include <algorithm>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

Values::Values(std::initializer_list<Item> items)
{
  for (const Item & item : items) {
    set(item.first, item.second);
  }
}

void Values::set(const std::string & key, const std::string & value)
{
  for (Item & item : items_) {
    if (item.first == key) {
      item.second = value;
      return;
    }
  }
  items_.emplace_back(key, value);
}

void Values::merge(const Values & other)
{
  for (const Item & item : other.items_) {
    set(item.first, item.second);
  }
}

bool Values::has(const std::string & key) const
{
  return find(key) != nullptr;
}

const std::string * Values::find(const std::string & key) const
{
  for (const Item & item : items_) {
    if (item.first == key) {
      return &item.second;
    }
  }
  return nullptr;
}

std::string Values::text(const std::string & key, const std::string & fallback) const
{
  const std::string * found = find(key);
  return found != nullptr ? *found : fallback;
}

bool Values::operator==(const Values & other) const
{
  std::vector<Item> mine = items_;
  std::vector<Item> theirs = other.items_;
  std::sort(mine.begin(), mine.end());
  std::sort(theirs.begin(), theirs.end());
  return mine == theirs;
}

}  // namespace rover_can_bus::supervisor
