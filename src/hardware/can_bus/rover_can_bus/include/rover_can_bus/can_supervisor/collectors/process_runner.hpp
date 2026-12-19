// ProcessRunner: runs a real program with a time limit and collects what it prints.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"

namespace rover_can_bus::supervisor
{

/// Starts programs with fork and exec, found on PATH, and waits for them at most a time limit.
/**
 * A program that does not end in time is killed. Safe to call from several threads.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::ProcessRunner runner;
 * const auto result = runner.run({"echo", "hi"}, 3.0);
 * EXPECT_EQ(result.code, 0);
 * EXPECT_EQ(result.output, "hi\n");
 * EXPECT_EQ(runner.run({"no-such-program"}, 3.0).outcome,
 *   rover_can_bus::supervisor::RunOutcome::kNotInstalled);
 * \endcode
 */
class ProcessRunner : public CommandRunner
{
public:
  CommandResult run(const std::vector<std::string> & argv, double timeout) override;
};

}  // namespace rover_can_bus::supervisor
