// SPDX-License-Identifier: MIT
// Exercise the installed production plugin and real ros2_control loaned
// interfaces. An optional URDF/SRDF pair enables model-backed lifecycle checks;
// it is supplied by the robot workspace and never copied into this repository.
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <wolf_msgs/srv/string.hpp>
#include <wolf_msgs/msg/controller_state.hpp>
#include <wolf_msgs/msg/mpc_observation.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <urdf/model.h>
#include <srdfdom/model.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Controller = controller_interface::ControllerInterface;
using Return = controller_interface::return_type;
using Trigger = std_srvs::srv::Trigger;
using Loader = pluginlib::ClassLoader<Controller>;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
std::string read(const std::string& path) {
  std::ifstream input(path);
  require(input.good(), "Could not read fixture " + path);
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
std::shared_ptr<Controller> create(Loader& loader, const std::string& name,
                                  const std::vector<rclcpp::Parameter>& parameters = {}) {
  auto controller = loader.createSharedInstance("wolf_controller/WolfController");
  require(controller->command_interface_configuration().names.empty(),
          "Command interfaces accessed the model before configuration");
  require(controller->state_interface_configuration().names.empty(),
          "State interfaces accessed the model before configuration");
  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  require(controller->init(name, "", 200, "/lifecycle_gate", options) == Return::OK,
          "Plugin initialization failed");
  return controller;
}

struct Interfaces {
  std::vector<double> commands, states;
  std::vector<hardware_interface::CommandInterface> command_handles;
  std::vector<hardware_interface::StateInterface> state_handles;
  std::vector<std::string> state_names;

  void assign(Controller& controller, const std::map<std::string, double>& posture,
              bool omit_imu = false, const std::string& omit_command = {}) {
    controller.release_interfaces();
    const auto command_names = controller.command_interface_configuration().names;
    state_names = controller.state_interface_configuration().names;
    require(command_names.size() == posture.size() && state_names.size() == 3 * posture.size() + 10,
            "Expected one effort command and three states per actuator plus ten IMU values");
    commands.assign(command_names.size(), 3.0);
    states.assign(state_names.size(), 0.0);
    command_handles.clear(); command_handles.reserve(command_names.size());
    state_handles.clear(); state_handles.reserve(state_names.size());
    std::vector<hardware_interface::LoanedCommandInterface> command_loans;
    std::vector<hardware_interface::LoanedStateInterface> state_loans;
    for (std::size_t i = 0; i < command_names.size(); ++i) {
      const auto split = command_names[i].rfind('/');
      const auto joint = command_names[i].substr(0, split);
      require(posture.count(joint) == 1 && command_names[i].substr(split + 1) == "effort",
              "Unexpected command interface " + command_names[i]);
      if (joint == omit_command) {
        commands[i] = 0.0;
        continue;
      }
      command_handles.emplace_back(joint, command_names[i].substr(split + 1), &commands[i]);
      command_loans.emplace_back(command_handles.back());
    }
    for (std::size_t i = 0; i < state_names.size(); ++i) {
      const auto split = state_names[i].rfind('/');
      const auto joint = state_names[i].substr(0, split);
      const auto interface = state_names[i].substr(split + 1);
      if (interface == "position") states[i] = posture.at(joint);
      if (interface == "orientation.w") states[i] = 1.0;
      if (interface == "linear_acceleration.z") states[i] = 9.81;
      if (omit_imu && interface == "orientation.w") continue;
      state_handles.emplace_back(joint, interface, &states[i]);
      state_loans.emplace_back(state_handles.back());
    }
    controller.assign_interfaces(std::move(command_loans), std::move(state_loans));
  }
  bool zero() const {
    return std::all_of(commands.begin(), commands.end(), [](double value) { return value == 0.0; });
  }
};

struct Executor {
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 3};
  std::thread thread;
  Executor(Controller& controller, const rclcpp::Node::SharedPtr& client) {
    executor.add_node(controller.get_node()->get_node_base_interface());
    executor.add_node(client);
    thread = std::thread([this] { executor.spin(); });
  }
  ~Executor() { executor.cancel(); thread.join(); }
};

void modelLifecycle(Loader& loader, const std::string& urdf_text, const std::string& srdf_text) {
  urdf::Model urdf;
  srdf::Model srdf;
  require(urdf.initString(urdf_text) && srdf.initString(urdf, srdf_text), "Invalid physical fixture model");
  std::map<std::string, double> posture;
  for (const auto& state : srdf.getGroupStates())
    if (state.name_ == "standdown")
      for (const auto& joint : state.joint_values_)
        if (joint.second.size() == 1) posture[joint.first] = joint.second.front();
  const bool arm_profile = posture.count("kinova_joint_4") != 0;
  require(posture.size() == (arm_profile ? 16 : 12), "Fixture must define every stand-down joint");
  const std::vector<rclcpp::Parameter> parameters{
    {"robot_description", urdf_text}, {"robot_description_semantic", srdf_text},
    {"robot_name", "lifecycle_gate"}, {"tf_prefix", "/"}, {"input_device", "none"},
    {"imu_sensor_name", "imu"}, {"period", 0.005}, {"use_sim_time", true},
    {"odom_topic", "odom"}, {"service_completion_timeout", arm_profile ? 0.7 : 0.2},
    {"default_cutoff_freq_qdot", 30.0}, {"default_cutoff_freq_gyroscope", 30.0},
    {"default_cutoff_freq_accelerometer", 30.0},
    {"default_base_linear_velocity_y", 0.25}, {"default_base_angular_velocity", 0.4}
  };
  Interfaces interfaces;  // Outlives the controller and every loan.
  auto controller = create(loader, "wolf_controller", parameters);
  std::int64_t tick = 1;
  const auto update = [&] {
    return controller->update(rclcpp::Time(tick++ * 5000000, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.005));
  };

  for (int cycle = 0; cycle < 2; ++cycle) {
    require(controller->configure().label() == "inactive", "Model configuration failed");
    {
      auto concurrent = create(loader, "second_wolf_controller", parameters);
      require(concurrent->configure().label() == "unconfigured",
              "A second controller in the same process was not rejected");
    }
    interfaces.assign(*controller, posture);
    require(controller->get_node()->activate().label() == "active", "Activation failed");
    require(interfaces.zero(), "Activation retained previous effort commands");
    for (int i = 0; i < 10; ++i) require(update() == Return::OK, "Idle update failed");
    const auto timed_update = [&](double period) {
      return controller->update(rclcpp::Time(tick++ * 5000000, RCL_ROS_TIME), rclcpp::Duration::from_seconds(period));
    };
    std::fill(interfaces.commands.begin(), interfaces.commands.end(), 4.0);
    for (int i = 0; i < 100; ++i) require(timed_update(0.0) == Return::OK, "Idle stalled clock was a fault");
    require(interfaces.zero(), "Idle zero period retained effort");
    std::fill(interfaces.commands.begin(), interfaces.commands.end(), 4.0);
    require(timed_update(0.5) == Return::OK && interfaces.zero(), "Idle clock jump was a fault or retained effort");
    require(update() == Return::OK, "Idle update after timing gaps failed");
    require(interfaces.zero(), "Idle controller commanded nonzero effort");

    auto client_node = std::make_shared<rclcpp::Node>("lifecycle_client", "/lifecycle_gate");
    {
      std::atomic<int> state_messages{0}, observation_messages{0}, odom_messages{0}, stop_messages{0};
      std::atomic<bool> saw_initializing{false};
      std::string last_state;
      std::mutex last_state_mutex;
      auto state_sub = client_node->create_subscription<wolf_msgs::msg::ControllerState>(
        "wolf_controller/controller_state", 10, [&](wolf_msgs::msg::ControllerState::ConstSharedPtr msg) {
          ++state_messages;
          { std::lock_guard<std::mutex> lock(last_state_mutex); last_state = msg->current_state; }
          if (msg->current_state == "INIT") saw_initializing.store(true);
        });
      auto observation_sub = client_node->create_subscription<wolf_msgs::msg::MpcObservation>(
        "wolf_controller/mpc_observation", 10, [&](wolf_msgs::msg::MpcObservation::ConstSharedPtr msg) {
          const auto finite = [](double value) { return std::isfinite(value); };
          if (msg->state.value.size() == 24 && msg->input.value.size() == 24 && std::isfinite(msg->time) &&
              std::all_of(msg->state.value.begin(), msg->state.value.end(), finite) &&
              std::all_of(msg->input.value.begin(), msg->input.value.end(), finite)) ++observation_messages;
        });
      auto odom_sub = client_node->create_subscription<nav_msgs::msg::Odometry>(
        "odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr) { ++odom_messages; });
      auto twist_sub = client_node->create_subscription<geometry_msgs::msg::Twist>(
        "wolf_planner/twist", 10, [&](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          if (msg->linear.x == 0.0 && msg->linear.y == 0.0 && msg->angular.z == 0.0) ++stop_messages;
        });
      Executor executor(*controller, client_node);
      auto down = client_node->create_client<Trigger>("wolf_controller/stand_down");
      auto up = client_node->create_client<Trigger>("wolf_controller/stand_up");
      auto mode = client_node->create_client<wolf_msgs::srv::String>("wolf_controller/set_control_mode");
      auto emergency = client_node->create_client<Trigger>("wolf_controller/emergency_stop");
      require(down->wait_for_service(3s) && up->wait_for_service(3s) && mode->wait_for_service(3s), "Controller services not discovered");
      const auto telemetry_deadline = std::chrono::steady_clock::now() + 3s;
      while ((state_messages == 0 || (!arm_profile && observation_messages == 0) ||
              odom_messages == 0 || stop_messages == 0) &&
             std::chrono::steady_clock::now() < telemetry_deadline) {
        require(update() == Return::OK, "Idle update failed while receiving telemetry");
        std::this_thread::sleep_for(5ms);
      }
      require(state_messages > 0 && odom_messages > 0 && stop_messages > 0,
              "Active lifecycle failed to publish controller state, odometry and selected zero twist over DDS");
      require(arm_profile ? observation_messages == 0 : observation_messages > 0,
              "Legacy 24/24 observation availability did not match the model profile");
      auto request = std::make_shared<wolf_msgs::srv::String::Request>(); request->data = "EXT";
      auto mode_result = mode->async_send_request(request);
      require(mode_result.wait_for(1s) == std::future_status::ready && !mode_result.get()->success,
              "Legacy EXT bypassed MPC readiness");
      auto completion = down->async_send_request(std::make_shared<Trigger::Request>());
      require(completion.wait_for(30ms) == std::future_status::timeout,
              "Stand-down acknowledged admission before a control cycle");
      const auto completion_deadline = std::chrono::steady_clock::now() + 1s;
      while (completion.wait_for(0ms) != std::future_status::ready && std::chrono::steady_clock::now() < completion_deadline) {
        require(update() == Return::OK, "Update failed while awaiting stand-down");
        std::this_thread::sleep_for(2ms);
      }
      require(completion.wait_for(0ms) == std::future_status::ready && completion.get()->success,
              "Completed stand-down did not return success");

      // Emergency service execution must remain available while stand-up waits.
      // Observe real INIT before stopping, then require interruption rather than
      // waiting for the original transition deadline to elapse.
      auto interrupted = up->async_send_request(std::make_shared<Trigger::Request>());
      const auto init_deadline = std::chrono::steady_clock::now() + 1s;
      while (!saw_initializing.load() && std::chrono::steady_clock::now() < init_deadline) {
        require(update() == Return::OK, "Update failed during interrupted stand-up");
        std::this_thread::sleep_for(2ms);
      }
      require(saw_initializing.load(), "Stand-up did not enter INIT");
      auto stop_result = emergency->async_send_request(std::make_shared<Trigger::Request>());
      require(stop_result.wait_for(1s) == std::future_status::ready && stop_result.get()->success,
              "A waiting posture callback blocked emergency stop");
      require(update() == Return::OK, "Emergency-stop update failed");
      require(interrupted.wait_for(1s) == std::future_status::ready, "Emergency stop did not release the transition waiter");
      const auto interrupted_response = interrupted.get();
      require(!interrupted_response->success && interrupted_response->message.find("interrupted") != std::string::npos,
              "Emergency stop failed to interrupt the operation generation");

      // A paused control clock must time out, then stop instead of applying the
      // expired stand-up command when update resumes.
      auto timeout = up->async_send_request(std::make_shared<Trigger::Request>());
      require(timeout.wait_for(1s) == std::future_status::ready && !timeout.get()->success,
              "Stand-up without update falsely completed or waited indefinitely");
      require(update() == Return::OK && interfaces.zero(), "Expired stand-up produced effort after resuming");

      // Once the robot is moving, timing gaps are limited again. A 5 ms period and
      // the default 0.1 s max_update_period allow 20 consecutive zero periods.
      int attempt = 0;
      const auto start_stand_up = [&] {
        for (int i = 0; i < 5; ++i) require(update() == Return::OK, "Controller did not settle before stand-up");
        saw_initializing.store(false);
        auto pending = up->async_send_request(std::make_shared<Trigger::Request>());
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        while (!saw_initializing.load() && std::chrono::steady_clock::now() < deadline) {
          require(update() == Return::OK, "Update failed while starting stand-up");
          std::this_thread::sleep_for(2ms);
        }
        std::lock_guard<std::mutex> lock(last_state_mutex);
        require(saw_initializing.load(), "Stand-up did not leave IDLE, last state " + last_state + ", attempt " + std::to_string(++attempt));
      };
      start_stand_up();
      const auto held = interfaces.commands;
      for (int i = 0; i < 10; ++i) require(timed_update(0.0) == Return::OK, "Zero period was treated as a fault");
      require(interfaces.commands == held, "Zero period did not hold the last efforts");
      require(update() == Return::OK, "Update after zero periods failed");
      for (int i = 0; i < 19; ++i) require(timed_update(0.0) == Return::OK, "Elapsed time did not reset the stall count");
      bool stalled = false;
      for (int i = 0; i < 3 && !stalled; ++i) stalled = timed_update(0.0) == Return::ERROR;
      require(stalled && interfaces.zero(), "Stalled clock was not stopped with zero effort");
      // controller_manager deactivates a controller that returned an error.
      require(controller->get_node()->deactivate().label() == "inactive", "Deactivation after stalled clock failed");
      interfaces.assign(*controller, posture);
      require(controller->get_node()->activate().label() == "active", "Rearm after stalled clock failed");
      attempt = 1;
      start_stand_up();
      require(timed_update(0.5) == Return::ERROR && interfaces.zero(), "Clock jump while moving was not stopped");
    }
    std::fill(interfaces.commands.begin(), interfaces.commands.end(), 4.0);
    const auto before = std::chrono::steady_clock::now();
    require(controller->get_node()->deactivate().label() == "inactive", "Deactivation failed");
    require(std::chrono::steady_clock::now() - before < 1s,
            "Paused ROS clock prevented the publisher thread from joining");
    require(interfaces.zero(), "Deactivation left effort on hardware");
    controller->release_interfaces();
    require(controller->get_node()->cleanup().label() == "unconfigured", "Cleanup failed");
    require(controller->command_interface_configuration().names.empty(), "Cleanup retained stale model interfaces");
  }

  if (arm_profile) {
    require(controller->configure().label() == "inactive", "Configuration before incomplete arm activation failed");
    interfaces.assign(*controller, posture, false, "kinova_joint_4");
    require(controller->get_node()->activate().label() != "active", "Missing arm effort interface was accepted");
    require(interfaces.zero(), "Failed arm activation retained hardware effort");
    controller->release_interfaces();
    if (controller->get_node()->get_current_state().label() == "inactive") controller->get_node()->cleanup();
  }
  require(controller->configure().label() == "inactive", "Configuration after cleanup failed");
  interfaces.assign(*controller, posture, true);
  require(controller->get_node()->activate().label() != "active", "Missing IMU interface was accepted");
  require(interfaces.zero(), "Failed activation retained hardware effort");
  controller->release_interfaces();
  if (controller->get_node()->get_current_state().label() == "inactive") controller->get_node()->cleanup();
  require(controller->configure().label() == "inactive", "Recovery after partial interface activation failed");
  interfaces.assign(*controller, posture);
  require(controller->get_node()->activate().label() == "active", "Reactivation after missing interface failed");
  require(update() == Return::OK, "Rearmed idle update failed");
  interfaces.states.front() = std::numeric_limits<double>::quiet_NaN();
  std::fill(interfaces.commands.begin(), interfaces.commands.end(), 5.0);
  require(update() == Return::ERROR && interfaces.zero(), "Nonfinite state was not stopped with zero effort");
  controller->get_node()->deactivate();
  interfaces.assign(*controller, posture);
  require(controller->get_node()->activate().label() == "active", "Sensor fault could not rearm through lifecycle");
  require(update() == Return::OK, "Valid state did not recover after lifecycle rearm");
  std::fill(interfaces.commands.begin(), interfaces.commands.end(), 6.0);
  require(controller->update(rclcpp::Time(std::int64_t{1}, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.005)) == Return::ERROR && interfaces.zero(),
          "Backwards controller clock did not zero effort");
  controller->get_node()->deactivate();
  controller->release_interfaces();
  controller->get_node()->cleanup();
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    Loader loader("controller_interface", "controller_interface::ControllerInterface");
    { auto never_initialized = loader.createSharedInstance("wolf_controller/WolfController"); }
    { auto unconfigured = create(loader, "unconfigured_controller"); }
    {
      auto invalid = create(loader, "invalid_controller", {{"period", 0.0}});
      require(invalid->configure().label() == "unconfigured", "Invalid period configuration succeeded");
    }
    if (argc == 3) modelLifecycle(loader, read(argv[1]), read(argv[2]));
    else require(argc == 1, "Usage: controller_lifecycle_test [robot.urdf robot.srdf]");
    rclcpp::shutdown();
    std::cout << "Installed plugin lifetime and lifecycle checks passed" << (argc == 3 ? " with physical model\n" : "\n");
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Lifecycle validation failed: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
