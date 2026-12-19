// ProcessRunner: fork, exec, read both outputs until the program ends or its time is up.
#include "rover_can_bus/can_supervisor/collectors/process_runner.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

namespace
{

using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;

// Both ends of a pipe, closed with the object; each closes on exec.
struct Pipe
{
  int ends[2] = {-1, -1};

  Pipe()
  {
    if (pipe2(ends, O_CLOEXEC) != 0) {
      ends[0] = -1;
      ends[1] = -1;
    }
  }

  ~Pipe()
  {
    close_end(0);
    close_end(1);
  }
  bool ok() const {return ends[0] >= 0 && ends[1] >= 0;}

  void close_end(int which)
  {
    if (ends[which] >= 0) {
      close(ends[which]);
      ends[which] = -1;
    }
  }
};

// In the child: only calls that are safe after fork, until exec.
[[noreturn]] void become(char * const argv[], Pipe & out, Pipe & err, Pipe & report)
{
  dup2(out.ends[1], STDOUT_FILENO);
  dup2(err.ends[1], STDERR_FILENO);
  execvp(argv[0], argv);
  const int failed = errno;
  const ssize_t written = write(report.ends[1], &failed, sizeof(failed));
  static_cast<void>(written);
  _exit(127);
}

// Reads standard output and error until both close; false when the deadline came first.
bool drain(
  Pipe & out, Pipe & err, Clock::time_point deadline, std::string & stdout_text,
  std::string & stderr_text)
{
  pollfd fds[2] = {{out.ends[0], POLLIN, 0}, {err.ends[0], POLLIN, 0}};
  std::string * texts[2] = {&stdout_text, &stderr_text};
  int open = 2;
  char buffer[4096];
  while (open > 0) {
    const auto left = std::chrono::duration_cast<Milliseconds>(deadline - Clock::now());
    if (left.count() <= 0) {
      return false;
    }
    if (poll(fds, 2, static_cast<int>(left.count())) < 0 && errno != EINTR) {
      return false;
    }
    for (int i = 0; i < 2; ++i) {
      if (fds[i].fd < 0 || fds[i].revents == 0) {
        continue;
      }
      const ssize_t got = read(fds[i].fd, buffer, sizeof(buffer));
      if (got > 0) {
        texts[i]->append(buffer, static_cast<std::size_t>(got));
      } else if (got == 0 || errno != EINTR) {
        fds[i].fd = -1;  // poll skips a negative descriptor
        --open;
      }
    }
  }
  return true;
}

int exit_code(int status)
{
  return WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status);
}

}  // namespace

CommandResult ProcessRunner::run(const std::vector<std::string> & argv, double timeout)
{
  if (argv.empty()) {
    return {RunOutcome::kNotInstalled, -1, ""};
  }
  std::vector<char *> args;
  for (const std::string & arg : argv) {
    args.push_back(const_cast<char *>(arg.c_str()));
  }
  args.push_back(nullptr);
  Pipe out;
  Pipe err;
  Pipe report;  // the child writes exec's errno here; it closes without a word when exec works
  if (!out.ok() || !err.ok() || !report.ok()) {
    return {RunOutcome::kNotInstalled, -1, "no pipe for " + argv[0]};
  }
  const std::chrono::duration<double> limit(timeout);
  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(limit);
  const pid_t child = fork();
  if (child < 0) {
    return {RunOutcome::kNotInstalled, -1, "no process for " + argv[0]};
  }
  if (child == 0) {
    become(args.data(), out, err, report);
  }
  out.close_end(1);
  err.close_end(1);
  report.close_end(1);
  int failed = 0;
  int status = 0;
  if (read(report.ends[0], &failed, sizeof(failed)) == static_cast<ssize_t>(sizeof(failed))) {
    waitpid(child, &status, 0);
    return {RunOutcome::kNotInstalled, -1, argv[0] + " could not be started"};
  }
  std::string stdout_text;
  std::string stderr_text;
  if (!drain(out, err, deadline, stdout_text, stderr_text)) {
    kill(child, SIGKILL);
    waitpid(child, &status, 0);
    return {RunOutcome::kTimedOut, -1, argv[0] + " did not end in time"};
  }
  waitpid(child, &status, 0);
  const int code = exit_code(status);
  return {RunOutcome::kDone, code, code == 0 ? stdout_text : stdout_text + stderr_text};
}

}  // namespace rover_can_bus::supervisor
