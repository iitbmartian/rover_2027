// Entry point of `ros2 run rover_can_bus can_supervisor`: spins the node on four threads.
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_supervisor/can_supervisor_node.hpp"

namespace
{

constexpr std::size_t kThreads = 4;

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), kThreads);
    // the executor holds the node weakly: this pointer keeps it alive while it spins
    const auto node = std::make_shared<rover_can_bus::supervisor::CanSupervisorNode>();
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("can_supervisor"), "bad parameter %s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
