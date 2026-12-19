// LinkJson: the values of `ip -json -details -statistics link show` and `tc -json` output, read by
// key name wherever iproute2 nests them.
#pragma once

#include <optional>
#include <string>

#include "rover_can_bus/can_supervisor/status/values.hpp"

namespace rover_can_bus::supervisor
{

/// One interface as `ip` shows it.
struct LinkFacts
{
  bool up = false;  ///< "UP" is among its flags
  Values values;    ///< iface_* keys, only those ip printed
};

/// Reads the JSON that iproute2 prints. Holds no state.
/**
 * A value is looked for by key name, depth first, since iproute2 versions nest it differently.
 *
 * \code{.cpp}
 * const auto facts = rover_can_bus::supervisor::LinkJson::link(
 *   R"([{"flags": ["UP"], "txqlen": 4, "linkinfo": {"info_data": {"state": "ERROR-ACTIVE"}}}])");
 * EXPECT_TRUE(facts->up);
 * EXPECT_EQ(facts->values.text("iface_state"), "ERROR-ACTIVE");
 * EXPECT_EQ(facts->values.text("iface_txqueuelen"), "4");
 * \endcode
 */
class LinkJson
{
public:
  /// The facts of the first interface in `text`; none when the text is no JSON list of objects.
  static std::optional<LinkFacts> link(const std::string & text);

  /// The first value under `key` anywhere in `text`, as text; none when absent or not JSON.
  static std::optional<std::string> first(const std::string & text, const std::string & key);
};

}  // namespace rover_can_bus::supervisor
