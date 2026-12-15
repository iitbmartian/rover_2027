#include "rover_can_bus/can_supervisor/links/frame_topics.hpp"

#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

namespace
{

std::string filled(const std::string & pattern, const std::string & board)
{
  const std::string mark = "{device}";
  std::string topic = pattern;
  for (std::size_t at = topic.find(mark); at != std::string::npos; at = topic.find(mark, at)) {
    topic.replace(at, mark.size(), board);
    at += board.size();
  }
  return topic;
}

}  // namespace

std::vector<FrameTopic> FrameTopics::of(
  const std::vector<BusWatch> & watches, const std::string & rx_pattern,
  const std::string & tx_pattern)
{
  std::vector<FrameTopic> found;
  for (const BusWatch & watch : watches) {
    for (const std::string & board : watch.boards) {
      found.push_back({filled(rx_pattern, board), board, "rx"});
      found.push_back({filled(tx_pattern, board), board, "tx"});
    }
  }
  return found;
}

std::vector<FrameTopic> FrameTopics::health(
  const std::vector<BusWatch> & watches, const std::string & pattern)
{
  std::vector<FrameTopic> found;
  for (const BusWatch & watch : watches) {
    for (const std::string & board : watch.boards) {
      found.push_back({filled(pattern, board), board, "health"});
    }
  }
  return found;
}

}  // namespace rover_can_bus::supervisor
