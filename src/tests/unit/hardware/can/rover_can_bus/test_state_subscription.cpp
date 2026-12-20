// StateSubscription: a state is heard from a latched and from a plain publisher, also when it was
// told before the node listened.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/topics/state_subscription.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{

using std_msgs::msg::Bool;

class StateSubscriptionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override {node_ = std::make_shared<rclcpp::Node>("state_subscription_test");}

  void listen()
  {
    state_ = std::make_unique<rover_can_bus::StateSubscription<Bool>>(
      *node_, "state", [this](const Bool & message) {heard_.push_back(message.data);});
  }

  static Bool told(bool value)
  {
    Bool message;
    message.data = value;
    return message;
  }

  // Runs the node until something was heard, at most 5 s.
  bool hears()
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (heard_.empty() && std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return !heard_.empty();
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rover_can_bus::StateSubscription<Bool>> state_;
  std::vector<bool> heard_;
};

TEST_F(StateSubscriptionTest, AStateToldBeforeItListenedIsHeardFromALatchedPublisher)
{
  const auto publisher = node_->create_publisher<Bool>(
    "state", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  publisher->publish(told(true));
  listen();
  ASSERT_TRUE(hears());
  EXPECT_TRUE(heard_.front());
}

TEST_F(StateSubscriptionTest, APublisherThatIsNotLatchedIsHeardOnce)
{
  listen();
  const auto publisher = node_->create_publisher<Bool>(
    "state", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  publisher->publish(told(true));
  ASSERT_TRUE(hears());
  EXPECT_EQ(heard_, std::vector<bool>{true});
}

}  // namespace
