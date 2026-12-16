// ControlArguments: the command line of can_control.
#pragma once

#include <string>
#include <vector>

namespace rover_can_bus
{

/// What the command line of can_control asks for: an action, boards and a service name.
/**
 * \code{.cpp}
 * const auto arguments = rover_can_bus::ControlArguments::parse(
 *   {"stop", "fr,fl", "wrist", "--service", "can/can1/control"});
 * EXPECT_EQ(arguments.action, "stop");
 * EXPECT_EQ(arguments.boards, (std::vector<std::string>{"fr", "fl", "wrist"}));
 * EXPECT_EQ(arguments.service, "can/can1/control");
 * \endcode
 */
struct ControlArguments
{
  std::string action;                ///< start, stop, restart or status
  std::vector<std::string> boards;   ///< empty: the whole stack
  std::string service;               ///< empty: the first bus's manager

  /// The text of `--help`.
  static std::string usage();

  /// Reads the words after the program name: the action, then boards (comma lists allowed), and
  /// `--service <name>` anywhere. \throws std::invalid_argument with the reason for a missing or
  /// unknown action, an unknown option or a service without a name.
  static ControlArguments parse(const std::vector<std::string> & words);
};

}  // namespace rover_can_bus
