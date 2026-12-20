// The Bench, program bench_node: plugin rover_bench::BenchNode. It serves the action run_action
// (rover_msgs/BenchRun) and the service stop_all_service (std_srvs/Trigger), and every tick_period
// sends what RunSchedule gives on <board>.command_topic, the board's hw/<board>/bench_command.
//
// Every value is a ROS parameter from rover_configs (configs/bench/boards.yaml) and can change
// while the node runs; BenchParameterTable says which act at once. The Bench sets no limit on the
// duty or the time of a run. A change of any other one ends
// every run with its zeros, then rebuilds the action, the service and the topics.
#include <cmath>
#include <cstddef>
#include <exception>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_bench/bench/bench_parameter_table.hpp"
#include "rover_bench/bench/bench_parameters.hpp"
#include "rover_bench/commands/command_maker.hpp"
#include "rover_bench/forms/board_form.hpp"
#include "rover_bench/runs/mux_watch.hpp"
#include "rover_bench/runs/run_schedule.hpp"
#include "rover_can_bus/common/clock_time.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"
#include "rover_can_bus/topics/state_subscription.hpp"
#include "rover_msgs/action/bench_run.hpp"
#include "rover_msgs/msg/odrive_board_command.hpp"
#include "rover_msgs/msg/odrive_board_state.hpp"
#include "rover_msgs/msg/stm32_board_command.hpp"
#include "rover_msgs/msg/stm32_servo_board_command.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rover_bench
{

namespace
{

using BenchRun = rover_msgs::action::BenchRun;
using GoalHandle = rclcpp_action::ServerGoalHandle<BenchRun>;
using Stm32Command = rover_msgs::msg::Stm32BoardCommand;
using ServoCommand = rover_msgs::msg::Stm32ServoBoardCommand;
using OdriveCommand = rover_msgs::msg::OdriveBoardCommand;

// {box: value} of a goal: every field that is not NaN and, for the servo, not below 0. A field the
// board has no box for and that is 0 is dropped later by RunSchedule::given, as it is the default.
Values goal_values(const BenchRun::Goal & goal)
{
  Values values;
  const std::map<std::string, double> fields{
    {"motor1", goal.motor1_duty}, {"motor2", goal.motor2_duty},
    {"input_velocity", goal.input_velocity}};
  for (const auto & field : fields) {
    if (!std::isnan(field.second)) {
      values[field.first] = field.second;
    }
  }
  if (goal.servo >= 0.0) {
    values[Box::kServo] = goal.servo;
  }
  return values;
}

}  // namespace

// One board: where its commands go, who drives it, and the goal running on it.
struct BenchBoard
{
  MessageKind message = MessageKind::kStm32;
  rclcpp::Publisher<Stm32Command>::SharedPtr stm32;
  rclcpp::Publisher<ServoCommand>::SharedPtr servo;
  rclcpp::Publisher<OdriveCommand>::SharedPtr odrive;
  std::unique_ptr<CommandMaker<OdriveCommand>> axis;
  std::string command_topic;  // where the runs go, which the mux of the board subscribes to
  std::string mux;            // the node name of that mux
  rclcpp::SubscriptionBase::SharedPtr source_listener;
  rclcpp::SubscriptionBase::SharedPtr state_listener;
  std::string source;
  std::shared_ptr<GoalHandle> goal;
  std::string stop_reason;  // set when the run was ended by a person, empty when its time ran out
};

class BenchNode : public rclcpp::Node
{
public:
  explicit BenchNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("bench", options)
  {
    const BenchParameters parameters(*this);
    auto entries = entries_of(parameters);
    rover_can_bus::ParameterChecks::check_set(*get_node_parameters_interface(), entries);
    use(parameters.settings());
    live_ = std::make_unique<rover_can_bus::LiveParameters>(
      get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
      std::move(entries), settings_.restart_delay,
      [this](const std::string & name, const rclcpp::ParameterValue &) {apply_live(name);},
      [this]() {
        RCLCPP_INFO(get_logger(), "restart: parameters changed, ending every run first");
        restarting_ = true;  // rebuilt by on_tick once the zeros of every run went out
        stop_every("the bench restarted");
      });
  }

private:
  std::vector<rover_can_bus::ParameterEntry> entries_of(const BenchParameters & parameters)
  {
    return BenchParameterTable::build(parameters.names());
  }

  // Takes the settings and builds the action, the service, the topics and the timer from them.
  void use(const BenchSettings & settings)
  {
    settings_ = settings;
    schedule_ = std::make_unique<RunSchedule>(settings_.forms, settings_.zero_frames);
    watch_ = std::make_unique<MuxWatch>(settings_.mux_hold);
    boards_.clear();
    for (const auto & form : settings_.forms) {
      add_board(form, settings_.topics.at(form.board()));
    }
    run_.reset();  // before a server of the same name is made
    stop_all_.reset();
    run_ = rclcpp_action::create_server<BenchRun>(
      this, settings_.run_action,
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const BenchRun::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GoalHandle> goal) {return on_cancel(goal);},
      [this](std::shared_ptr<GoalHandle> goal) {on_goal(goal);});
    stop_all_ = create_service<std_srvs::srv::Trigger>(
      settings_.stop_all_service,
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        stop_every("stop_all");
        response->success = true;
        response->message = "every run stopped";
      });
    brake_ = std::make_unique<rover_can_bus::StateSubscription<std_msgs::msg::Bool>>(
      *this, settings_.safety_brake_topic,
      [this](const std_msgs::msg::Bool & brake) {on_brake(brake.data);});
    start_ticks();
  }

  void start_ticks()
  {
    timer_ = create_wall_timer(rover_can_bus::period(settings_.tick_period), [this] {on_tick();});
  }

  void add_board(const BoardForm & form, const BoardTopics & topics)
  {
    BenchBoard & board = boards_[form.board()];
    board.message = form.message();
    board.command_topic = topics.command;
    board.mux = topics.mux;
    const auto commands = rclcpp::QoS(
      rclcpp::KeepLast(static_cast<std::size_t>(settings_.command_depth))).reliable();
    board.source_listener = create_subscription<std_msgs::msg::String>(
      topics.source, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [&board](std_msgs::msg::String::ConstSharedPtr source) {board.source = source->data;});
    if (form.message() == MessageKind::kStm32) {
      board.stm32 = create_publisher<Stm32Command>(topics.command, commands);
      return;
    }
    if (form.message() == MessageKind::kStm32Servo) {
      board.servo = create_publisher<ServoCommand>(topics.command, commands);
      return;
    }
    board.odrive = create_publisher<OdriveCommand>(topics.command, commands);
    board.axis = std::make_unique<CommandMaker<OdriveCommand>>(settings_.axis);
    board.state_listener = create_subscription<rover_msgs::msg::OdriveBoardState>(
      topics.state, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [&board](rover_msgs::msg::OdriveBoardState::ConstSharedPtr state) {
        board.axis->heard_state(state->axis_state, rover_can_bus::steady_now());
      });
  }

  // Takes a live value: every value is read again, as one set_parameters may change several.
  void apply_live(const std::string & name)
  {
    try {
      const BenchSettings fresh = BenchParameters(*this).settings();
      settings_.restart_delay = fresh.restart_delay;
      live_->set_restart_delay(fresh.restart_delay);
      schedule_->set_zero_frames(fresh.zero_frames);
      watch_->set_hold(fresh.mux_hold);
      for (auto & entry : boards_) {
        if (entry.second.axis) {
          entry.second.axis->set_numbers(fresh.axis);
        }
      }
      if (fresh.tick_period != settings_.tick_period) {
        settings_.tick_period = fresh.tick_period;
        start_ticks();
      }
      RCLCPP_INFO(get_logger(), "parameter %s is now set", name.c_str());
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        get_logger(), "parameter %s: the old values stay: %s", name.c_str(), error.what());
    }
  }

  void rebuild()
  {
    restarting_ = false;
    try {
      const BenchParameters fresh(*this);
      auto entries = entries_of(fresh);
      use(fresh.settings());
      live_->set_entries(std::move(entries));
      live_->set_restart_delay(settings_.restart_delay);
      RCLCPP_INFO(get_logger(), "restart: rebuilt, %zu boards", boards_.size());
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "restart failed, the old parts keep running: %s", error.what());
    }
  }

  void on_goal(const std::shared_ptr<GoalHandle> & goal)
  {
    const auto & asked = *goal->get_goal();
    const auto found = boards_.find(asked.board);
    std::string why;
    if (braked_) {
      why = "the brake is engaged";
    } else if (restarting_) {
      why = "the bench is restarting";
    } else if (found != boards_.end() && !mux_listens(found->second)) {
      why = "no command mux of " + asked.board + " listens: is its board node running?";
    } else {
      why = schedule_->start(
        asked.board, schedule_->given(asked.board, goal_values(asked)), asked.seconds,
        rover_can_bus::steady_now());
    }
    if (!why.empty()) {
      finish(goal, "refused", why, false);
      return;
    }
    BenchBoard & board = found->second;
    if (board.goal && board.goal->is_active()) {
      finish(board.goal, "stopped", "a newer run of " + asked.board, false);
    }
    board.goal = goal;
    board.stop_reason.clear();
    watch_->begin(asked.board, rover_can_bus::steady_now());
  }

  // Whether the command mux of the board hears what the Bench sends: a subscriber of the topic that
  // is the node of that mux. Another node on the topic, such as ros2 topic echo, does not count.
  bool mux_listens(const BenchBoard & board) const
  {
    for (const auto & subscriber : get_subscriptions_info_by_topic(board.command_topic)) {
      if (subscriber.node_name() == board.mux) {
        return true;
      }
    }
    return false;
  }

  // Ends the run of a board whose mux no longer carries it, so that a mux or a board node that
  // restarts does not bring an old run back by itself.
  void end_runs_without_a_mux(double now)
  {
    for (auto & entry : boards_) {
      if (!schedule_->running(entry.first)) {
        watch_->end(entry.first);
        continue;
      }
      const std::string why = watch_->check(
        entry.first, mux_listens(entry.second), entry.second.source, now);
      if (!why.empty()) {
        RCLCPP_WARN(get_logger(), "%s: the run ends", why.c_str());
        entry.second.stop_reason = why;
        schedule_->stop(entry.first);
      }
    }
  }

  rclcpp_action::CancelResponse on_cancel(const std::shared_ptr<GoalHandle> & goal)
  {
    for (auto & entry : boards_) {
      if (entry.second.goal == goal) {
        schedule_->stop(entry.first);
        entry.second.stop_reason = "cancelled";
      }
    }
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void stop_every(const std::string & reason)
  {
    for (auto & entry : boards_) {
      if (schedule_->running(entry.first)) {
        entry.second.stop_reason = reason;
      }
    }
    schedule_->stop_all();
  }

  // The brake is above the Bench: engaging it ends every run, so that releasing it starts no motor.
  void on_brake(bool engaged)
  {
    if (engaged && !braked_) {
      stop_every("the brake was engaged");
    }
    braked_ = engaged;
  }

  void on_tick()
  {
    const double now = rover_can_bus::steady_now();
    end_runs_without_a_mux(now);
    for (const auto & sent : schedule_->tick(now)) {
      send(boards_.at(sent.first), sent.second, now);
    }
    for (auto & entry : boards_) {
      report(entry.first, entry.second, now);
    }
    if (restarting_ && schedule_->quiet()) {
      rebuild();
    }
  }

  void send(BenchBoard & board, const Values & values, double now)
  {
    if (board.message == MessageKind::kStm32) {
      auto command = stm32_maker_.make(values, now);
      command->header.stamp = get_clock()->now();
      board.stm32->publish(*command);
      return;
    }
    if (board.message == MessageKind::kStm32Servo) {
      auto command = servo_maker_.make(values, now);
      command->header.stamp = get_clock()->now();
      board.servo->publish(*command);
      return;
    }
    auto command = board.axis->make(values, now);
    if (command) {
      command->header.stamp = get_clock()->now();
      board.odrive->publish(*command);
    }
  }

  // Feedback while the board runs; the result once it no longer does.
  void report(const std::string & name, BenchBoard & board, double now)
  {
    if (!board.goal || !board.goal->is_active()) {
      return;
    }
    if (schedule_->running(name)) {
      auto feedback = std::make_shared<BenchRun::Feedback>();
      feedback->remaining = schedule_->remaining(name, now);
      feedback->source = board.source;
      board.goal->publish_feedback(feedback);
      return;
    }
    if (board.stop_reason.empty()) {
      finish(board.goal, "finished", "", false);
    } else {
      finish(board.goal, "stopped", board.stop_reason, board.goal->is_canceling());
    }
    board.goal.reset();
  }

  static void finish(
    const std::shared_ptr<GoalHandle> & goal, const std::string & outcome,
    const std::string & reason, bool cancelled)
  {
    auto result = std::make_shared<BenchRun::Result>();
    result->outcome = outcome;
    result->reason = reason;
    if (cancelled) {
      goal->canceled(result);
    } else if (outcome == "finished") {
      goal->succeed(result);
    } else {
      goal->abort(result);
    }
  }

  BenchSettings settings_;
  std::unique_ptr<rover_can_bus::LiveParameters> live_;
  std::unique_ptr<RunSchedule> schedule_;
  std::unique_ptr<MuxWatch> watch_;
  std::map<std::string, BenchBoard> boards_;
  CommandMaker<Stm32Command> stm32_maker_;
  CommandMaker<ServoCommand> servo_maker_;
  rclcpp_action::Server<BenchRun>::SharedPtr run_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_all_;
  std::unique_ptr<rover_can_bus::StateSubscription<std_msgs::msg::Bool>> brake_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool braked_ = false;
  bool restarting_ = false;  // a changed restart parameter waits for the runs to end
};

}  // namespace rover_bench

RCLCPP_COMPONENTS_REGISTER_NODE(rover_bench::BenchNode)
