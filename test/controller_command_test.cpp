// SPDX-License-Identifier: MIT
// Native DDS routing test using the production device handlers, mux and wrapper.
// A real robot model supplies joint/velocity configuration. ACTIVE is a routing
// fixture here: dynamics/stand-up are exercised by the separate controller gate.
#include <wolf_controller/controller_wrapper.h>
#include <wolf_controller/devices/twist.h>
#include <wolf_controller_utils/ros2_param_getter.h>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <chrono>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Twist = geometry_msgs::msg::Twist;
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
std::string read(const char* path) {
  std::ifstream input(path);
  require(input.good(), "Could not read physical routing fixture");
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
struct Spinner {
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 2};
  std::thread thread;
  Spinner(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node, const rclcpp::Node::SharedPtr& client) {
    executor.add_node(node->get_node_base_interface());
    executor.add_node(client);
    thread = std::thread([this] { executor.spin(); });
  }
  ~Spinner() { executor.cancel(); thread.join(); }
};
void test(const std::string& urdf, const std::string& srdf) {
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wolf_controller", "/routing_gate");
  wolf_controller_utils::ScopedLocalControllerParamNode scope(node);
  wolf_controller::ControllerCore core;
  require(core.init(0.005, urdf, srdf, "routing_gate"), "Physical fixture core initialization failed");
  node->declare_parameter("default_base_linear_velocity", 0.5);
  node->declare_parameter("default_base_linear_velocity_y", 0.25);
  node->declare_parameter("default_base_angular_velocity", 0.4);
  ControllerRosWrapper wrapper(node, &core);
  DevicesHandler devices;
  devices.addDevice(DevicesHandler::HIGH, std::make_shared<TwistHandler>(node, &core, "wolf_controller/priority_twist"));
  devices.addDevice(DevicesHandler::LOW, std::make_shared<TwistHandler>(node, &core, "wolf_controller/twist"));
  node->configure(); node->activate();
  wrapper.setActive(true);
  core.getStateMachine()->setCurrentState(wolf_controller::StateMachine::ACTIVE);

  auto client = std::make_shared<rclcpp::Node>("command_client", "/routing_gate");
  auto navigation = client->create_publisher<Twist>("wolf_controller/twist", 1);
  auto priority = client->create_publisher<Twist>("wolf_controller/priority_twist", 1);
  std::mutex received_mutex;
  Twist received;
  std::size_t received_count = 0;
  auto subscription = client->create_subscription<Twist>("wolf_planner/twist", 10,
    [&](Twist::ConstSharedPtr message) {
      std::lock_guard<std::mutex> lock(received_mutex);
      received = *message;
      ++received_count;
    });
  Spinner spinner(node, client);
  const auto discover_by = Clock::now() + 3s;
  while ((navigation->get_subscription_count() == 0 || priority->get_subscription_count() == 0) && Clock::now() < discover_by)
    std::this_thread::sleep_for(5ms);
  require(navigation->get_subscription_count() > 0 && priority->get_subscription_count() > 0,
          "Command receivers were not discovered");

  const auto cycle = [&] {
    devices.writeToOutput(0.005);
    wrapper.updateExternalReferences();
    wrapper.publishSelectedTwist(devices.selectedCommand());
  };
  const auto await_selected = [&](double x, double y, double yaw, const char* reason) {
    std::size_t previous;
    { std::lock_guard<std::mutex> lock(received_mutex); previous = received_count; }
    const auto deadline = Clock::now() + 1s;
    while (Clock::now() < deadline) {
      cycle();
      {
        std::lock_guard<std::mutex> lock(received_mutex);
        if (received_count > previous && std::abs(received.linear.x - x) < 1e-10 &&
            std::abs(received.linear.y - y) < 1e-10 && std::abs(received.angular.z - yaw) < 1e-10) return;
      }
      std::this_thread::sleep_for(5ms);
    }
    throw std::runtime_error(reason);
  };

  Twist nav; nav.linear.x = 0.2; nav.linear.y = 0.1;
  navigation->publish(nav);
  await_selected(0.2, 0.1, 0.0, "Navigation command was not forwarded");
  Twist manual; manual.linear.x = -0.3; manual.angular.z = 0.2;
  priority->publish(manual);
  await_selected(-0.3, 0.0, 0.2, "Manual priority did not preempt navigation");
  priority->publish(Twist{});
  await_selected(0.0, 0.0, 0.0, "Zero priority Twist did not stop the planner channel");

  // Keep the stop lease alive while the navigation sample ages. After both
  // expire, a preempted stale command must not be replayed.
  const auto hold_until = Clock::now() + 650ms;
  while (Clock::now() < hold_until) {
    priority->publish(Twist{});
    cycle();
    std::this_thread::sleep_for(10ms);
  }
  const auto expire_at = Clock::now() + 550ms;
  while (Clock::now() < expire_at) { cycle(); std::this_thread::sleep_for(5ms); }
  await_selected(0.0, 0.0, 0.0, "Expired navigation replayed after the stop lease ended");
  navigation->publish(nav);
  await_selected(0.2, 0.1, 0.0, "Fresh navigation could not reacquire after stop expiry");

  Twist bounded; bounded.linear.x = 99.0; bounded.linear.y = -99.0; bounded.angular.z = 99.0;
  priority->publish(bounded);
  await_selected(0.5, -0.25, 0.4, "Scalar and per-axis velocity limits were not enforced");
  Twist invalid; invalid.linear.x = std::numeric_limits<double>::quiet_NaN();
  priority->publish(invalid);
  await_selected(0.0, 0.0, 0.0, "Nonfinite priority command did not stop output");

  devices.reset(); wrapper.setActive(false);
  core.getStateMachine()->setCurrentState(wolf_controller::StateMachine::IDLE);
  navigation->publish(nav);
  await_selected(0.0, 0.0, 0.0, "Inactive controller forwarded nonzero velocity");
  devices.reset(); wrapper.setActive(true);
  core.getStateMachine()->setCurrentState(wolf_controller::StateMachine::ACTIVE);
  await_selected(0.0, 0.0, 0.0, "Reactivation replayed a previous activation's command");
  navigation->publish(nav);
  await_selected(0.2, 0.1, 0.0, "Fresh command after reactivation was not forwarded");
  wrapper.setActive(false); devices.reset(); node->deactivate();
}
}  // namespace
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    require(argc == 3, "Usage: controller_command_test robot.urdf robot.srdf");
    test(read(argv[1]), read(argv[2]));
    rclcpp::shutdown();
    std::cout << "Native DDS command selection, priority zero stop, timeout, bounds and rearm passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
