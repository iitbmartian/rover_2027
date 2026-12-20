// The machine as the collectors see it: programs to run and files to read. Tests pass fakes.
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

/// How a program run ended.
enum class RunOutcome
{
  kDone,          ///< it ran and ended; see the exit code
  kNotInstalled,  ///< it could not be started
  kTimedOut,      ///< it did not end within the time limit and was killed
};

/// The end of one program run.
struct CommandResult
{
  RunOutcome outcome = RunOutcome::kDone;
  int code = 0;        ///< exit code, minus the signal number for a program a signal ended
  std::string output;  ///< standard output, then standard error when the program failed

  bool ran() const {return outcome == RunOutcome::kDone;}
};

/// Runs a program with a time limit. ProcessRunner runs real ones.
class CommandRunner
{
public:
  virtual ~CommandRunner() = default;
  /// Runs `argv` (the program, then its arguments) for at most `timeout` s.
  virtual CommandResult run(const std::vector<std::string> & argv, double timeout) = 0;
};

/// Reads text files, /proc and /sys included. FileReader reads real ones.
class DiskFiles
{
public:
  virtual ~DiskFiles() = default;
  /// The text of the file at `path`, none when it cannot be read.
  virtual std::optional<std::string> read(const std::string & path) = 0;
};

/// The machine's own files.
/**
 * \code{.cpp}
 * rover_can_bus::supervisor::FileReader files;
 * EXPECT_FALSE(files.read("/no/such/file").has_value());
 * \endcode
 */
class FileReader : public DiskFiles
{
public:
  std::optional<std::string> read(const std::string & path) override;
};

}  // namespace rover_can_bus::supervisor
