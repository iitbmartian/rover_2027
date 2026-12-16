// The service that stops and starts single boards, and the list of the stopped ones. Needs rclcpp.
#pragma once

#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/board_rules/board_specs.hpp"
#include "rover_can_bus/can_bus/driver/driver.hpp"
#include "rover_can_bus/can_bus/topics/board_topics.hpp"
#include "rover_msgs/srv/can_boards.hpp"

namespace rover_can_bus
{

// Remembers which boards are stopped and tells the driver. The choice holds while the process
// runs, also across a deactivate and activate. Every method but handle() wants the node's mutex
// held.
//
// Example (inside the node):
//   gate_ = std::make_unique<BoardGateService>(logger, devices, parameters.stopped_at_start());
//   // in the service callback:
//   gate_->handle(request, response, mutex_, driver_, topics_);
class BoardGateService
{
public:
  using CanBoards = rover_msgs::srv::CanBoards;

  BoardGateService(
    rclcpp::Logger logger, const std::vector<DeviceSpec> & devices, std::set<std::string> stopped)
  : logger_(logger), devices_(devices), stopped_(std::move(stopped)) {}

  // Stops or starts the named boards (none named: all) and answers. An unknown name refuses the
  // whole request. Takes the mutex after that check. driver and topics may be null.
  void handle(
    const CanBoards::Request & request, CanBoards::Response & response, std::mutex & mutex,
    const std::unique_ptr<Driver> & driver, const std::unique_ptr<BoardTopics> & topics);

  // The choice, given to a driver that was just made.
  void apply(Driver & driver, const BoardTopics & topics) const;

  bool is_stopped(const std::string & name) const {return stopped_.count(name) != 0;}
  // The stopped boards in the order of the devices, comma separated.
  std::string stopped_list() const;

private:
  rclcpp::Logger logger_;
  const std::vector<DeviceSpec> & devices_;
  std::set<std::string> stopped_;
};

}  // namespace rover_can_bus
