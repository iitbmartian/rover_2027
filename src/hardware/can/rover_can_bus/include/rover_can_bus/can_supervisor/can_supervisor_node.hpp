// can_supervisor: brings the CAN drivers up, keeps watching them and publishes one summary.
//
// Run with `ros2 launch rover_can_bus can.launch.py` (supervisor:=true), or alone:
// `ros2 run rover_can_bus can_supervisor --ros-args --params-file <names.yaml>
// --params-file <supervisor.yaml> --params-file <share/rover_configs/ros/can_supervisor.yaml>`
// with irq_priority set.
//
// One node per rover. It configures and activates every driver in the order of
// configs/can/buses.yaml and brings a fallen one back when recover is on. It forwards `start`,
// `stop` and `restart` to the manager of each bus. It publishes the latched summary can/status as
// a DiagnosticArray at status_rate: a status per bus, per board, one for the machine and one
// overall with its reason. It sends no frame and never changes a board: a driver's lifecycle and
// the managers' commands are all it uses. A stop it forwarded stays a stop. Read-only collectors
// add the interface, the controller, the supply, the boards' frames and a flight recorder
// snapshot (see docs/can/supervisor.md). A board whose frames arrive but whose board node reports
// its heartbeat not ready (hw/<board>/health) is shown unhealthy.
//
// Parameters change while the node runs. The live ones (SupervisorParameterTable) take effect at
// once. A change of any other one rebuilds the rules, links, subscriptions, services and timers in
// place after restart_delay.
#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_beats.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_collector.hpp"
#include "rover_can_bus/can_supervisor/collectors/collector_set.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can_bus/can_supervisor/collectors/process_runner.hpp"
#include "rover_can_bus/can_supervisor/collectors/recorder/flight_recorder.hpp"
#include "rover_can_bus/can_supervisor/collectors/recorder/snapshot_trigger.hpp"
#include "rover_can_bus/can_supervisor/control/supervisor_rules.hpp"
#include "rover_can_bus/can_supervisor/links/bus_links.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"
#include "rover_can_bus/can_supervisor/supervisor_parameters.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_msgs/msg/board_heartbeat.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "rover_msgs/srv/can_control.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rover_can_bus::supervisor
{

/// The supervisor of the CAN system: one per rover, started by can.launch.py.
/**
 * It never moves hardware, so it has no safe state to command on exit: the drivers and managers
 * keep running when it ends, and a driver stays in the lifecycle state it was in. The callbacks
 * run on the threads of a multi-threaded executor and share the rules under one mutex.
 *
 * \code{.cpp}
 * rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
 * const auto node = std::make_shared<rover_can_bus::supervisor::CanSupervisorNode>();
 * executor.add_node(node);  // held weakly: keep the pointer while it spins
 * executor.spin();
 * \endcode
 */
class CanSupervisorNode : public rclcpp::Node
{
public:
  CanSupervisorNode();

private:
  using CanControl = rover_msgs::srv::CanControl;
  using Trigger = std_srvs::srv::Trigger;
  using Links = std::vector<std::pair<std::string, std::shared_ptr<BusLinks>>>;

  void build();
  void rebuild();
  void apply_live(const std::string & name, const rclcpp::ParameterValue & value);
  void make_collectors();
  void make_cycle_timer();
  void make_publish_timer();
  void make_collect_timer();
  void subscribe();

  void on_health(const std::string & bus, const rover_msgs::msg::CanHealth & message);
  void on_beat(const rover_msgs::msg::BoardHeartbeat & message);
  void on_frame(
    const std::string & board, const std::string & way, const rover_msgs::msg::CanFrame & message);
  void on_state(const std::string & bus, const std::string & label, double asked);
  void on_step(const std::string & bus, Step step, bool success);
  void cycle();
  void collect();
  void publish();
  void on_snapshot(
    const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response);
  void on_control(
    const CanControl::Request::SharedPtr request, CanControl::Response::SharedPtr response);

  HealthReading with_restarts(HealthReading reading, double now);
  std::map<std::string, Report> details(double now);
  std::string noticed(double now) const;
  std::string take_snapshot(const std::string & reason, const std::vector<Row> & rows, double now);
  std::shared_ptr<BusLinks> links_of(const std::string & bus) const;

  SupervisorParameters parameters_;
  std::unique_ptr<LiveParameters> live_;
  ProcessRunner runner_;
  FileReader files_;

  mutable std::mutex mutex_;  // guards the rules and everything below up to the publishers
  std::unique_ptr<CanSupervisor> rules_;
  Links links_;
  std::shared_ptr<CollectorSet> collectors_;
  std::unique_ptr<BoardCollector> boards_;
  BoardBeats beats_;  // what the board nodes say of their boards' heartbeats
  std::unique_ptr<FlightRecorder> recorder_;
  std::unique_ptr<SnapshotTrigger> trigger_;
  std::vector<Row> rows_;
  std::map<std::string, HealthReading> health_;  // by bus, with the board nodes' heartbeats
  std::map<std::string, std::pair<HealthReading, double>> raw_;  // by bus: the manager's, its time
  std::pair<std::string, double> snapshot_;      // path, steady time
  MachineReading machine_;

  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::CallbackGroup::SharedPtr publish_group_;
  rclcpp::CallbackGroup::SharedPtr collect_group_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Service<CanControl>::SharedPtr control_service_;
  rclcpp::Service<Trigger>::SharedPtr snapshot_service_;
  rclcpp::TimerBase::SharedPtr cycle_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr collect_timer_;
};

}  // namespace rover_can_bus::supervisor
