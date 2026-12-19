// Values: the key and text pairs shown beside one status row.
#pragma once

#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus::supervisor
{

/// Text values shown beside a status row, in the order their keys were first set.
/**
 * Setting a key again keeps its place, as a Python dict does. Two Values are equal when they hold
 * the same pairs in any order.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::Values values{{"bus", "can0"}, {"load", "0.10"}};
 * values.set("bus", "can1");
 * EXPECT_EQ(values.text("bus"), "can1");
 * EXPECT_EQ(values.items().front().first, "bus");
 * EXPECT_EQ(values.text("missing", "none"), "none");
 * \endcode
 */
class Values
{
public:
  using Item = std::pair<std::string, std::string>;

  Values() = default;
  /// The items set in their order; a key given twice keeps its last value.
  Values(std::initializer_list<Item> items);

  /// Sets `key` to `value`, in its old place when it was set before.
  void set(const std::string & key, const std::string & value);
  /// Sets every item of `other`, in its order.
  void merge(const Values & other);

  /// Whether `key` was set.
  bool has(const std::string & key) const;
  /// The value of `key`, nullptr when it was not set.
  const std::string * find(const std::string & key) const;
  /// The value of `key`, `fallback` when it was not set.
  std::string text(const std::string & key, const std::string & fallback = "") const;

  bool empty() const {return items_.empty();}
  std::size_t size() const {return items_.size();}
  const std::vector<Item> & items() const {return items_;}

  /// The same pairs, in any order.
  bool operator==(const Values & other) const;
  bool operator!=(const Values & other) const {return !(*this == other);}

private:
  std::vector<Item> items_;
};

}  // namespace rover_can_bus::supervisor
