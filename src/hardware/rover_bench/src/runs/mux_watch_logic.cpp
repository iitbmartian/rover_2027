#include "rover_bench/runs/mux_watch.hpp"

#include <sstream>

namespace rover_bench
{

std::string MuxWatch::check(
  const std::string & board, bool listens, const std::string & source, double now)
{
  const auto found = last_bench_.find(board);
  if (found == last_bench_.end()) {
    return "";
  }
  if (!listens) {
    return "the command mux of " + board + " stopped listening";
  }
  if (source == "bench") {
    found->second = now;
    return "";
  }
  if (now - found->second > hold_) {
    std::ostringstream why;
    why << "the command mux of " << board << " says " << (source.empty() ? "nothing" : source)
        << ", not bench, for more than " << hold_ << " s";
    return why.str();
  }
  return "";
}

}  // namespace rover_bench
