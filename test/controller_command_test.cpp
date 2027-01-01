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

void checkFaultRearm(wolf_controller::ControllerCore& core, ControllerRosWrapper& wrapper,
                    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
                    const rclcpp::Node::SharedPtr& client) {
  using Trigger = std_srvs::srv::Trigger;
  using State = wolf_controller::StateMachine;
  using Core = wolf_controller::ControllerCore;
  auto up = client->create_client<Trigger>("wolf_controller/stand_up");
  auto emergency = client->create_client<Trigger>("wolf_controller/emergency_stop");
  require(up->wait_for_service(3s) && emergency->wait_for_service(3s), "Rearm services not discovered");
  auto* state = core.getStateMachine();
  const auto publish = [&] { wrapper.publish(node->now(), rclcpp::Duration::from_seconds(0.005)); };
  const auto fault = [&] {
    auto response = emergency->async_send_request(std::make_shared<Trigger::Request>());
    require(response.wait_for(1s) == std::future_status::ready && response.get()->success,
            "Emergency service did not admit the deterministic fault");
    wrapper.updateExternalReferences();
    require(state->getCurrentState() == State::ANOMALY, "Control thread did not apply emergency stop");
    publish();
  };

  // Hold the real state machine between updates to make the public-service
  // ordering deterministic. These checks do not claim a physical stand-up.
  try {
    core.standUp(false);
    fault();
    auto rejected = up->async_send_request(std::make_shared<Trigger::Request>());
    require(rejected.wait_for(1s) == std::future_status::ready && !rejected.get()->success,
            "Stand-up was accepted while ANOMALY was published");
    state->updateStateMachine(0.005);
    require(state->getCurrentState() == State::IDLE && state->getPreviousState() == State::ANOMALY,
            "Fault did not expose the pending IDLE transition");
    publish();
    // A request already reported rejected must not remain in the queue and
    // become actionable after the fault has cleared.
    wrapper.updateExternalReferences();
    const bool rejected_did_not_replay = core.getPosture() == Core::posture_t::DOWN;
    std::cout << "FAULT_REARM rejected_request_not_replayed=" << rejected_did_not_replay << '\n';
    core.standUp(false);  // Isolate the next ordering case even on the failing baseline.
    state->updateStateMachine(0.005);

    fault();
    state->updateStateMachine(0.005);
    require(state->getCurrentState() == State::IDLE && state->getPreviousState() == State::ANOMALY,
            "Fresh rearm did not start in the deferred fault-exit window");
    publish();
    auto fresh = up->async_send_request(std::make_shared<Trigger::Request>());
    const auto admission_deadline = Clock::now() + 1s;
    while (core.getPosture() != Core::posture_t::UP && Clock::now() < admission_deadline) {
      // Apply the actual queued service command without consuming the pending
      // ANOMALY exit. This is the plugin's apply-commands-before-core ordering.
      wrapper.updateExternalReferences();
      std::this_thread::sleep_for(2ms);
    }
    require(core.getPosture() == Core::posture_t::UP, "Fresh stand-up never reached the control thread");
    require(fresh.wait_for(0ms) != std::future_status::ready, "Stand-up acknowledged admission as completion");
    state->updateStateMachine(0.005);
    if (core.getRobotModel()->getNumberArms() != 0) {
      // The fresh request must survive the arm's explicit settling period.
      for (int tick = 1; tick < 100; ++tick) {
        require(state->getCurrentState() == State::IDLE && core.getPosture() == Core::posture_t::UP,
                "The arm either rearmed before settling or lost the explicit stand-up");
        state->updateStateMachine(0.005);
      }
    }
    const bool fresh_survived_exit = state->getCurrentState() == State::INIT &&
                                    core.getPosture() == Core::posture_t::UP;
    std::cout << "FAULT_REARM fresh_idle_request_survived_exit=" << fresh_survived_exit << '\n';
    // Interrupt the intentionally incomplete operation before joining executor
    // threads, on both passing and failing baselines.
    wrapper.setActive(false);
    require(fresh.wait_for(1s) == std::future_status::ready && !fresh.get()->success,
            "Incomplete rearm operation did not release on deactivation");
    require(rejected_did_not_replay, "Rejected fault-state stand-up replayed after IDLE");
    require(fresh_survived_exit, "Deferred fault exit erased a fresh stand-up after visible IDLE");
  } catch (...) {
    wrapper.setActive(false);
    throw;
  }
}

void test(const std::string& urdf, const std::string& srdf) {
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wolf_controller", "/routing_gate");
  wolf_controller_utils::ScopedLocalControllerParamNode scope(node);
  wolf_controller::ControllerCore core;
  require(core.init(0.005, urdf, srdf, "routing_gate"), "Physical fixture core initialization failed");
  node->declare_parameter("default_base_linear_velocity", 0.5);
  node->declare_parameter("default_base_linear_velocity_y", 0.25);
  node->declare_parameter("default_base_angular_velocity", 0.4);
  node->declare_parameter("service_completion_timeout", 2.0);
  // Fault/rearm checks publish the real task telemetry, as configured by the
  // production plugin before constructing its ROS wrapper.
  {
    auto parameter_client = std::make_shared<rclcpp::Node>("parameter_client", "/routing_gate");
    Spinner parameter_services(node, parameter_client);
    core.getIDProblem()->init("routing_gate", 0.005);
  }
  const auto& foot = core.getIDProblem()->getFootTasks().at("lf_foot");
  Eigen::Affine3d reported_pose;
  foot->getActualPose(reported_pose);
  Eigen::Affine3d measured_pose;
  require(core.getRobotModel()->getPose("lf_foot", measured_pose), "Physical fixture foot lookup failed");
  require(measured_pose.translation().norm() > 0.01, "Physical fixture cannot distinguish a default task pose");
  require(reported_pose.matrix().isApprox(measured_pose.matrix()),
          "Cartesian task actual pose did not match the measured model");

  auto& model = *core.getRobotModel();
  const auto& base = model.getBaseLinkName();
  const wolf_wbid::IDVariables variables(model.getJointNum(), model.getFootNames(),
                                        wolf_wbid::IDVariables::ContactModel::POINT_CONTACT);
  wolf_wbid::CartesianTask relative_task("relative_foot_probe", model, "lf_foot", base, variables);
  relative_task.reset();
  relative_task.update();
  const auto relative_jacobian = relative_task.A().topRows(3).leftCols(model.getJointNum());
  require(relative_jacobian.leftCols(6).norm() < 1e-8,
          "Base-relative Cartesian objective depends on floating-base motion");
  constexpr double perturbation = 1e-6;
  for (int coordinate = 0; coordinate < model.getJointNum(); ++coordinate) {
    auto before = model.getJointPositions();
    auto after = before;
    before(coordinate) -= perturbation;
    after(coordinate) += perturbation;
    Eigen::Affine3d pose_before, pose_after;
    require(model.getPose(before, "lf_foot", base, pose_before) &&
            model.getPose(after, "lf_foot", base, pose_after), "Relative pose finite difference failed");
    const auto derivative = (pose_after.translation() - pose_before.translation()) / (2.0 * perturbation);
    require((relative_jacobian.col(coordinate) - derivative).norm() < 1e-7,
            "Base-relative Cartesian Jacobian disagrees with finite differences");
  }
  model.update();
  const auto& stand_down = model.getStandDownJointPostion();
  for (int index = FLOATING_BASE_DOFS; index < model.getJointNum(); ++index) {
    core.setJointPosition(index, stand_down(index));
  }
  core.update(0.005);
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
  checkFaultRearm(core, wrapper, node, client);
  wrapper.setActive(false); devices.reset(); node->deactivate();
}
}  // namespace
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    require(argc == 3, "Usage: controller_command_test robot.urdf robot.srdf");
    test(read(argv[1]), read(argv[2]));
    rclcpp::shutdown();
    std::cout << "Native DDS command selection, priority zero stop, timeout, bounds and fault-rearm ordering passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
