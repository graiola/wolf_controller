/**
 * @file controller.cpp
 * @author Gennaro Raiola
 * @date 12 June, 2019
 * @brief This file contains the constructor, destructor, init, stopping and other facilities for the
 * WoLF controller.
 */

// WoLF
#include <wolf_controller/controller_plugin.h>
#include <wolf_controller/controller_wrapper.h>
#include <wolf_controller/devices/joy.h>
#include <wolf_controller/devices/twist.h>
#include <wolf_controller/devices/keyboard.h>

// WoLF controller utils
#include <wolf_controller_utils/tools.h>
#include <wolf_controller_utils/ros2_param_getter.h>

// STL
#include <array>

// ROS
#include <tf2/transform_datatypes.h>
#if __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.hpp>
#elif __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.h>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.h>
#elif __has_include(<tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen.hpp>
#else
  #include <tf2_eigen/tf2_eigen.h>
#endif
using namespace wolf_controller_utils;

namespace wolf_controller {

WolfController::WolfController() = default;

WolfController::~WolfController()
{
  clearRuntime();
}

void WolfController::stopPublisher()
{
  stopping_.store(true, std::memory_order_release);
  publisher_wakeup_.notify_all();
  if (odom_publisher_thread_.joinable()) odom_publisher_thread_.join();
}

void WolfController::zeroEffortCommands()
{
  for (auto& command : command_interfaces_)
    if (command.get_interface_name() == hardware_interface::HW_IF_EFFORT)
      command.set_value(0.0);
}

void WolfController::clearRuntime()
{
  active_ = false;
  stopPublisher();
  zeroEffortCommands();
  tf_broadcaster_.reset();
  odom_pub_.reset();
  joint_handles_.clear();
  imu_handle_.reset();
  if (ros_wrapper_) ros_wrapper_->setActive(false);
  devices_.clear();
  ros_wrapper_.reset();
  scoped_param_node_.reset();
  controller_.reset();
  joint_names_.clear();
  configured_ = false;
  have_previous_time_ = false;
  odometry_snapshot_ = OdometrySnapshot{};
}

void WolfController::declareCartesianGains(const std::string& task)
{
  const auto prefix = "gains." + task + ".";
  auto_declare<std::string>(prefix + "type", "");
  auto_declare<double>(prefix + "lambda1", NAN);
  auto_declare<double>(prefix + "lambda2", NAN);
  auto_declare<double>(prefix + "weight", NAN);
  for (const auto& axis : wolf_controller_utils::_cartesian_names) {
    auto_declare<double>(prefix + "Kp." + axis, NAN);
    auto_declare<double>(prefix + "Kd." + axis, NAN);
  }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_init()
{
  try
  {
    // with the lifecycle node being initialized, we can declare parameters
    auto_declare<double>("period",            0.001);
    auto_declare<double>("max_update_period", 0.1);
    auto_declare<double>("odom_publish_rate", 250.0);
    auto_declare<std::string>("robot_description", "");
    auto_declare<std::string>("robot_description_semantic", "");
    auto_declare<std::string>("robot_name",      "");
    auto_declare<std::string>("tf_prefix",       "");
    auto_declare<std::string>("imu_sensor_name", "");
    auto_declare<std::string>("input_device",    "");
    auto_declare<bool>("use_contact_sensors", false);
    auto_declare<bool>("use_effort_command_for_estimation", false);
    auto_declare<bool>("publish_odom_tf",     true);
    auto_declare<bool>("publish_odom_msg",    true);
    auto_declare<std::string>("odom_topic",   "wolf_controller/odometry/robot");
    auto_declare<double>("default_duty_factor", 0.3);
    auto_declare<double>("default_swing_frequency", 3.0);
    auto_declare<double>("default_contact_threshold", 50.0);
    auto_declare<bool>("wpg_require_measured_touchdown", false);
    auto_declare<bool>("powered_park", false);
    auto_declare<double>("arm_wpg_swing_frequency", 3.0);
    auto_declare<double>("arm_wpg_step_height", 0.06);
    auto_declare<double>("default_step_height", 0.05);
    auto_declare<double>("max_step_height", 0.15);
    auto_declare<double>("max_step_length", 0.5);
    auto_declare<double>("default_step_reflex_contact_threshold", 50.0 / 3.0);
    auto_declare<double>("default_step_reflex_max_retraction", 0.15 / 2.0);
    auto_declare<double>("max_base_height", 0.5);
    auto_declare<double>("max_base_roll", 2.0 * M_PI);
    auto_declare<double>("max_base_pitch", 2.0 * M_PI);
    auto_declare<double>("min_base_roll", -2.0 * M_PI);
    auto_declare<double>("min_base_pitch", -2.0 * M_PI);
    auto_declare<double>("default_base_linear_velocity", 0.5);
    auto_declare<double>("default_base_linear_velocity_x", NAN);
    auto_declare<double>("default_base_linear_velocity_y", NAN);
    auto_declare<double>("default_base_linear_velocity_z", NAN);
    auto_declare<double>("default_base_angular_velocity", 0.5);
    auto_declare<double>("default_base_angular_velocity_roll", NAN);
    auto_declare<double>("default_base_angular_velocity_pitch", NAN);
    auto_declare<double>("default_base_angular_velocity_yaw", NAN);
    auto_declare<double>("default_friction_cones_mu", 0.7);
    auto_declare<double>("default_cutoff_freq_gyroscope", 300.0);
    auto_declare<double>("default_cutoff_freq_accelerometer", 300.0);
    auto_declare<double>("default_cutoff_freq_qdot", 300.0);
    auto_declare<double>("default_push_recovery_sensibility", 0.0);
    auto_declare<bool>("activate_com_z", true);
    auto_declare<bool>("activate_postural", false);
    auto_declare<bool>("activate_angular_momentum", true);
    auto_declare<bool>("activate_joint_position_limits", false);
    auto_declare<double>("regularization", 1e-3);
    auto_declare<std::string>("qp_solver", "qpOASES");
    auto_declare<double>("min_forces_weight", 0.0);
    auto_declare<double>("min_qddot_weight", 0.0);
    auto_declare<std::string>("estimation_position_type", "kalman_filter");
    auto_declare<std::string>("estimation_orientation_type", "imu_magnetometer");
    auto_declare<bool>("activate_push_recovery", false);
    auto_declare<bool>("activate_step_reflex", false);

    // Gains parameters
    // Leg proportional gains (Kp_leg)
    auto_declare<double>("gains.Kp_leg.haa",       NAN);
    auto_declare<double>("gains.Kp_leg.hfe",       NAN);
    auto_declare<double>("gains.Kp_leg.kfe",       NAN);

    // Leg derivative gains (Kd_leg)
    auto_declare<double>("gains.Kd_leg.haa",       NAN);
    auto_declare<double>("gains.Kd_leg.hfe",       NAN);
    auto_declare<double>("gains.Kd_leg.kfe",       NAN);

    for (const auto* task : {"lf_foot", "rf_foot", "lh_foot", "rh_foot", "waist"})
      declareCartesianGains(task);

    const std::vector<std::string> wrench_tasks = {"lf_foot_wrench", "rf_foot_wrench", "lh_foot_wrench", "rh_foot_wrench"};
    for(const auto& wrench_task : wrench_tasks)
    {
      auto_declare<double>("gains."+wrench_task+".lambda1", NAN);
      auto_declare<double>("gains."+wrench_task+".weight",  NAN);
    }

    // Gains for center of mass. Keep both "com" and "CoM" for backward compatibility.
    for(const auto& com_task_name : std::vector<std::string>{"com", "CoM"})
    {
      auto_declare<double>("gains."+com_task_name+".lambda1", NAN);
      auto_declare<double>("gains."+com_task_name+".lambda2", NAN);
      auto_declare<double>("gains."+com_task_name+".Kp.x",    NAN);
      auto_declare<double>("gains."+com_task_name+".Kp.y",    NAN);
      auto_declare<double>("gains."+com_task_name+".Kp.z",    NAN);
      auto_declare<double>("gains."+com_task_name+".Kd.x",    NAN);
      auto_declare<double>("gains."+com_task_name+".Kd.y",    NAN);
      auto_declare<double>("gains."+com_task_name+".Kd.z",    NAN);
      auto_declare<double>("gains."+com_task_name+".weight",  NAN);
    }

    auto_declare<double>("gains.postural.lambda1", NAN);
    auto_declare<double>("gains.postural.lambda2", NAN);
    auto_declare<double>("gains.postural.weight",  NAN);

    // Gains for angular momentum
    auto_declare<double>("gains.angular_momentum.lambda1", NAN);
    auto_declare<double>("gains.angular_momentum.K.roll",  NAN);
    auto_declare<double>("gains.angular_momentum.K.pitch", NAN);
    auto_declare<double>("gains.angular_momentum.K.yaw",   NAN);
    auto_declare<double>("gains.angular_momentum.weight",  NAN);

  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration WolfController::command_interface_configuration() const
{
  if (!configured_)
    return {controller_interface::interface_configuration_type::NONE, {}};
  std::vector<std::string> conf_names;
  for (const auto & joint_name : joint_names_)
  {
    conf_names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL, conf_names};
}

controller_interface::InterfaceConfiguration WolfController::state_interface_configuration() const
{
  std::vector<std::string> conf_names;
  if (!configured_)
    return {controller_interface::interface_configuration_type::NONE, {}};
  const std::string& imu_name = imu_name_;

  // Add POSITION, VELOCITY, and EFFORT interfaces for the joints
  for (const auto & joint_name : joint_names_)
  {
    conf_names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    conf_names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
    conf_names.push_back(joint_name + "/" + hardware_interface::HW_IF_EFFORT);
  }

  // Add IMU interfaces
  conf_names.push_back(imu_name + "/orientation.x");
  conf_names.push_back(imu_name + "/orientation.y");
  conf_names.push_back(imu_name + "/orientation.z");
  conf_names.push_back(imu_name + "/orientation.w");
  conf_names.push_back(imu_name + "/angular_velocity.x");
  conf_names.push_back(imu_name + "/angular_velocity.y");
  conf_names.push_back(imu_name + "/angular_velocity.z");
  conf_names.push_back(imu_name + "/linear_acceleration.x");
  conf_names.push_back(imu_name + "/linear_acceleration.y");
  conf_names.push_back(imu_name + "/linear_acceleration.z");

  return {controller_interface::interface_configuration_type::INDIVIDUAL, conf_names};
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_configure(const rclcpp_lifecycle::State&)
{
  clearRuntime();
  try {
    // Acquire the process lease before changing the shared parameter context.
    controller_ = std::make_shared<ControllerCore>();
    scoped_param_node_ = std::make_unique<ScopedLocalControllerParamNode>(get_node());


    std::string urdf, srdf;
    std::string input_device = "keyboard";

    // configure
    period_ = get_node()->get_parameter("period").as_double();
    max_update_period_ = get_node()->get_parameter("max_update_period").as_double();
    odom_pub_rate_ = get_node()->get_parameter("odom_publish_rate").as_double();
    if (!std::isfinite(period_) || period_ <= 0.0 ||
        !std::isfinite(max_update_period_) || max_update_period_ < period_ ||
        !std::isfinite(odom_pub_rate_) || odom_pub_rate_ <= 0.0)
      throw std::invalid_argument("Controller period, maximum update period and odometry rate must be finite and positive");
    std::string ns = get_node()->get_namespace();
    if (ns == "/")
      ns.clear();
    if (get_node()->has_parameter("robot_name"))
      get_node()->get_parameter("robot_name", robot_name_);
    if (robot_name_.empty())
      robot_name_         = get_string_parameter_from_remote_node(ns + "/robot_description/robot_name");
    if (robot_name_.empty())
    {
      std::string clean_ns = ns;
      while (!clean_ns.empty() && clean_ns.front() == '/')
        clean_ns.erase(0, 1);
      robot_name_ = clean_ns;
    }
    tf_prefix_          = get_node()->get_parameter("tf_prefix").as_string();
    urdf = get_node()->get_parameter("robot_description").as_string();
    srdf = get_node()->get_parameter("robot_description_semantic").as_string();
    if (urdf.empty()) urdf = get_string_parameter_from_remote_node(ns + "/robot_description/description");
    if (srdf.empty()) srdf = get_string_parameter_from_remote_node(ns + "/robot_description_semantic/description");
    if (urdf.empty() || srdf.empty())
      throw std::invalid_argument("A complete robot URDF and SRDF are required");
    imu_name_           = get_node()->get_parameter("imu_sensor_name").as_string();
    input_device        = get_node()->get_parameter("input_device").as_string();
    if (get_node()->get_parameter("use_contact_sensors").as_bool())
      throw std::invalid_argument("External contact sensor interfaces are not implemented; use the model estimator");
    use_effort_command_for_estimation_ =
      get_node()->get_parameter("use_effort_command_for_estimation").as_bool();
    publish_odom_tf_    = get_node()->get_parameter("publish_odom_tf").as_bool();
    publish_odom_msg_   = get_node()->get_parameter("publish_odom_msg").as_bool();
    odom_topic_         = get_node()->get_parameter("odom_topic").as_string();

    if (tf_prefix_.empty())
    {
      tf_prefix_ = robot_name_;
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Parameter 'tf_prefix' was empty, falling back to robot_name '%s'.",
        tf_prefix_.c_str());
    }

    if (imu_name_.empty())
    {
      imu_name_ = "imu";
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Parameter 'imu_sensor_name' was empty, falling back to '%s'.",
        imu_name_.c_str());
    }

    if (odom_topic_.empty() || odom_topic_ == "wolf_controller/odometry/robot")
    {
      odom_topic_ = "odometry/robot";
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Parameter 'odom_topic' was unset/defaulted, falling back to '%s'.",
        odom_topic_.c_str());
    }

    fixTFprefix(tf_prefix_);

    // Initialize the exclusively owned controller core.
    if (!controller_->init(period_, urdf, srdf, robot_name_))
      throw std::runtime_error("Controller core initialization failed");
    auto* model = controller_->getRobotModel();
    joint_names_ = controller_->getJointNames();
    if (joint_names_.empty() ||
        static_cast<int>(joint_names_.size()) != model->getJointNum() - FLOATING_BASE_DOFS) {
      throw std::invalid_argument("The semantic model must name every actuated joint");
    }
    for (std::size_t index = 0; index < joint_names_.size(); ++index) {
      if (model->getJointIndex(joint_names_[index]) != FLOATING_BASE_DOFS + static_cast<int>(index)) {
        throw std::invalid_argument("Invalid actuator coordinate for " + joint_names_[index]);
      }
    }
    for (const auto& end_effector : model->getEndEffectorNames())
      declareCartesianGains(end_effector);
    for (const auto& arm : model->getArmNames()) {
      const auto count = model->getLimbJointsIds(arm).size();
      for (std::size_t index = 0; index < count; ++index) {
        const auto suffix = ".j" + std::to_string(index);
        auto_declare<double>("gains.Kp_arm" + suffix, NAN);
        auto_declare<double>("gains.Kd_arm" + suffix, NAN);
      }
    }
    // Allocate solvers, task nodes and parameter interfaces during configuration,
    // never from the periodic control loop.
    controller_->getIDProblem()->init(robot_name_, period_);
    base_link_frame_ = controller_->getRobotModel()->getBaseLinkName();
    if (base_link_frame_.empty() || base_link_frame_ == WORLD_FRAME_NAME)
      throw std::runtime_error("A distinct model base link is required");
    if (input_device != "ps3" && input_device != "xbox" && input_device != "spacemouse" &&
        input_device != "keyboard" && input_device != "none" && !input_device.empty())
      throw std::invalid_argument("Unknown input_device: " + input_device);

    if(input_device == "ps3")
      devices_.addDevice(DevicesHandler::priority_t::MEDIUM,std::make_shared<Ps3JoyHandler>(get_node(),controller_.get(),"wolf_controller/joy")); // Ps3 joy
    else if(input_device == "xbox")
      devices_.addDevice(DevicesHandler::priority_t::MEDIUM,std::make_shared<XboxJoyHandler>(get_node(),controller_.get(),"wolf_controller/joy")); // Xbox joy
    else if(input_device == "spacemouse")
      devices_.addDevice(DevicesHandler::priority_t::MEDIUM,std::make_shared<SpaceJoyHandler>(get_node(),controller_.get(),"wolf_controller/joy")); // Space joy
    else if(input_device == "keyboard")
      devices_.addDevice(DevicesHandler::priority_t::MEDIUM,std::make_shared<KeyboardHandler>(get_node(),controller_.get(),"wolf_controller/keyboard")); // Keyboard
    devices_.addDevice(DevicesHandler::priority_t::HIGH,std::make_shared<TwistHandler>(get_node(),controller_.get(),"wolf_controller/priority_twist")); // Twist
    devices_.addDevice(DevicesHandler::priority_t::LOW,std::make_shared<TwistHandler>(get_node(),controller_.get(),"wolf_controller/twist")); // Twist

    ros_wrapper_ = std::make_shared<ControllerRosWrapper>(get_node(),controller_.get());

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(get_node());
    if (publish_odom_msg_)
      odom_pub_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 100);

    ros_wrapper_->setActive(false);
    configured_ = true;
    return CallbackReturn::SUCCESS;
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Controller configuration failed: %s", error.what());
    clearRuntime();
    return CallbackReturn::FAILURE;
  }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_activate(const rclcpp_lifecycle::State &previous_state)
{
  if (!configured_ || !controller_ || !ros_wrapper_) return CallbackReturn::ERROR;
  stopPublisher();
  active_ = false;
  zeroEffortCommands();
  joint_handles_.clear();
  imu_handle_.reset();
  std::vector<JointHandle> handles;
  handles.reserve(joint_names_.size());

  for (const auto &joint_name : joint_names_)
  {
    RCLCPP_INFO(get_node()->get_logger(), "Activating joint %s", joint_name.c_str());

    // Position handle
    const auto position_handle = std::find_if(
        state_interfaces_.cbegin(), state_interfaces_.cend(),
        [&joint_name](const auto &interface) {
          return interface.get_prefix_name() == joint_name &&
                 interface.get_interface_name() == hardware_interface::HW_IF_POSITION;
        });

    if (position_handle == state_interfaces_.cend())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to find position state handle for joint %s", joint_name.c_str());
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    // Velocity handle
    const auto velocity_handle = std::find_if(
        state_interfaces_.cbegin(), state_interfaces_.cend(),
        [&joint_name](const auto &interface) {
          return interface.get_prefix_name() == joint_name &&
                 interface.get_interface_name() == hardware_interface::HW_IF_VELOCITY;
        });

    if (velocity_handle == state_interfaces_.cend())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to find velocity state handle for joint %s", joint_name.c_str());
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    // Effort state handle
    const auto effort_state_handle = std::find_if(
        state_interfaces_.cbegin(), state_interfaces_.cend(),
        [&joint_name](const auto &interface) {
          return interface.get_prefix_name() == joint_name &&
                 interface.get_interface_name() == hardware_interface::HW_IF_EFFORT;
        });

    if (effort_state_handle == state_interfaces_.cend())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to find effort state handle for joint %s", joint_name.c_str());
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    // Effort command handle
    const auto effort_command_handle = std::find_if(
        command_interfaces_.begin(), command_interfaces_.end(),
        [&joint_name](const auto &interface) {
          return interface.get_prefix_name() == joint_name &&
                 interface.get_interface_name() == hardware_interface::HW_IF_EFFORT;
        });

    if (effort_command_handle == command_interfaces_.end())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to find effort command handle for joint %s", joint_name.c_str());
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    // Add joint handle
    handles.emplace_back(
        JointHandle{
            std::ref(*position_handle),
            std::ref(*velocity_handle),
            std::ref(*effort_state_handle),
            std::ref(*effort_command_handle),
            joint_name});
  }

  // Handle IMU state interfaces
  const std::string imu_name = imu_name_; // Assume imu_name_ is initialized

  const auto find_imu_handle = [this, &imu_name](const std::string &interface_name) {
    return std::find_if(
        state_interfaces_.cbegin(), state_interfaces_.cend(),
        [&imu_name, &interface_name](const auto &interface) {
          return interface.get_prefix_name() == imu_name && interface.get_interface_name() == interface_name;
        });
  };

  auto orientation_x = find_imu_handle("orientation.x");
  auto orientation_y = find_imu_handle("orientation.y");
  auto orientation_z = find_imu_handle("orientation.z");
  auto orientation_w = find_imu_handle("orientation.w");

  auto angular_velocity_x = find_imu_handle("angular_velocity.x");
  auto angular_velocity_y = find_imu_handle("angular_velocity.y");
  auto angular_velocity_z = find_imu_handle("angular_velocity.z");

  auto linear_acceleration_x = find_imu_handle("linear_acceleration.x");
  auto linear_acceleration_y = find_imu_handle("linear_acceleration.y");
  auto linear_acceleration_z = find_imu_handle("linear_acceleration.z");

  if (orientation_x == state_interfaces_.cend() || orientation_y == state_interfaces_.cend() ||
      orientation_z == state_interfaces_.cend() || orientation_w == state_interfaces_.cend() ||
      angular_velocity_x == state_interfaces_.cend() || angular_velocity_y == state_interfaces_.cend() ||
      angular_velocity_z == state_interfaces_.cend() || linear_acceleration_x == state_interfaces_.cend() ||
      linear_acceleration_y == state_interfaces_.cend() || linear_acceleration_z == state_interfaces_.cend())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to find required IMU state interfaces");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
  }

  imu_handle_ = std::make_unique<IMUHandle>(
      std::ref(*orientation_x), std::ref(*orientation_y), std::ref(*orientation_z), std::ref(*orientation_w),
      std::ref(*angular_velocity_x), std::ref(*angular_velocity_y), std::ref(*angular_velocity_z),
      std::ref(*linear_acceleration_x), std::ref(*linear_acceleration_y), std::ref(*linear_acceleration_z), imu_name);

  joint_handles_ = std::move(handles);
  devices_.reset();
  ros_wrapper_->setActive(true);
  controller_->selectPosture("DOWN");
  controller_->getStateMachine()->setCurrentState(StateMachine::IDLE);
  have_previous_time_ = false;
  zero_period_cycles_ = 0;
  odometry_snapshot_ = OdometrySnapshot{};
  publisher_failed_.store(false, std::memory_order_release);
  stopping_.store(false, std::memory_order_release);
  // controller_interface registers our lifecycle callback instead of the
  // LifecycleNode default. Explicitly activate its managed publishers.
  get_node()->on_activate(previous_state);
  try {
    odom_publisher_thread_ = std::thread([this] {
      try {
        odomPublisher();
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_node()->get_logger(), "Odometry publisher failed: %s", error.what());
        publisher_failed_.store(true, std::memory_order_release);
      }
    });
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not start odometry publisher: %s", error.what());
    on_deactivate(previous_state);
    return CallbackReturn::ERROR;
  }
  active_ = true;
  return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_deactivate(const rclcpp_lifecycle::State& previous_state)
{
  active_ = false;
  stopPublisher();
  zeroEffortCommands();
  devices_.reset();
  if (ros_wrapper_) ros_wrapper_->setActive(false);
  get_node()->on_deactivate(previous_state);
  if (controller_) {
    controller_->selectPosture("DOWN");
    controller_->getStateMachine()->setCurrentState(StateMachine::IDLE);
  }
  joint_handles_.clear();
  imu_handle_.reset();
  have_previous_time_ = false;
  return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_cleanup(const rclcpp_lifecycle::State& state)
{
  on_deactivate(state);
  clearRuntime();
  return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_error(const rclcpp_lifecycle::State& state)
{
  return on_cleanup(state);
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn WolfController::on_shutdown(const rclcpp_lifecycle::State& state)
{
  return on_cleanup(state);
}

bool WolfController::readJoints()
{
  for (unsigned int i = 0; i < joint_handles_.size(); i++)
  {
    double effort_for_estimation = 0.0;
    if (use_effort_command_for_estimation_)
    {
      double cmd = joint_handles_[i].effort_command_.get().get_value();
      if (std::isfinite(cmd))
        effort_for_estimation = cmd;
      else
      {
        double st = joint_handles_[i].effort_state_.get().get_value();
        if (std::isfinite(st))
          effort_for_estimation = st;
      }
    }
    else
    {
      double st = joint_handles_[i].effort_state_.get().get_value();
      if (std::isfinite(st))
        effort_for_estimation = st;
    }

    double pos = joint_handles_[i].position_state_.get().get_value();
    double vel = joint_handles_[i].velocity_state_.get().get_value();
    if (!std::isfinite(pos) || !std::isfinite(vel)) return false;
    controller_->setJointPosition(i+FLOATING_BASE_DOFS, pos);
    controller_->setJointVelocity(i+FLOATING_BASE_DOFS, vel);
    controller_->setJointAcceleration(i+FLOATING_BASE_DOFS, 0.0); // The joint state interface has no acceleration measurement.
    controller_->setJointEffort(i+FLOATING_BASE_DOFS, effort_for_estimation);
  }
  return true;
}

bool WolfController::readImu()
{
  double qw = imu_handle_->orientation_w_.get().get_value();
  double qx = imu_handle_->orientation_x_.get().get_value();
  double qy = imu_handle_->orientation_y_.get().get_value();
  double qz = imu_handle_->orientation_z_.get().get_value();
  if (std::isfinite(qw) && std::isfinite(qx) && std::isfinite(qy) && std::isfinite(qz))
  {
    tmp_quat_.w() = qw;
    tmp_quat_.x() = qx;
    tmp_quat_.y() = qy;
    tmp_quat_.z() = qz;
    if (tmp_quat_.norm() > 1e-4)
    {
      tmp_quat_.normalize();
      controller_->setImuOrientation(tmp_quat_);
    } else return false;
  } else return false;

  double gx = imu_handle_->angular_velocity_x_.get().get_value();
  double gy = imu_handle_->angular_velocity_y_.get().get_value();
  double gz = imu_handle_->angular_velocity_z_.get().get_value();
  if (std::isfinite(gx) && std::isfinite(gy) && std::isfinite(gz))
  {
    tmp_gyro_.x() = gx;
    tmp_gyro_.y() = gy;
    tmp_gyro_.z() = gz;
    controller_->setImuGyroscope(tmp_gyro_);
  } else return false;

  double ax = imu_handle_->linear_acceleration_x_.get().get_value();
  double ay = imu_handle_->linear_acceleration_y_.get().get_value();
  double az = imu_handle_->linear_acceleration_z_.get().get_value();
  if (std::isfinite(ax) && std::isfinite(ay) && std::isfinite(az))
  {
    tmp_acc_.x() = ax;
    tmp_acc_.y() = ay;
    tmp_acc_.z() = az;
    controller_->setImuAccelerometer(tmp_acc_);
  } else return false;
  return true;
}

controller_interface::return_type WolfController::update(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  if (!active_ || !configured_ || !controller_ || !ros_wrapper_ || !imu_handle_ ||
      joint_handles_.size() != joint_names_.size()) {
    zeroEffortCommands();
    return controller_interface::return_type::ERROR;
  }
  const double dt = period.seconds();
  // IDLE commands zero effort; skip zero periods and overruns after checking inputs.
  // Other states may hold the last efforts across repeated zero periods only
  // within the nominal-cycle max_update_period budget. Backward time and
  // invalid sensor values remain errors in every state.
  const bool idle = controller_->getStateMachine()->getCurrentState() == StateMachine::IDLE;
  const bool zero_period = dt == 0.0;
  const bool overrun = dt > max_update_period_;
  const bool clock_stalled = !idle && zero_period && ++zero_period_cycles_ * period_ > max_update_period_;
  if (publisher_failed_.load(std::memory_order_acquire) ||
      !std::isfinite(dt) || dt < 0.0 || (overrun && !idle) || clock_stalled ||
      (have_previous_time_ && time.nanoseconds() < prev_time_.nanoseconds()) ||
      !readJoints() || !readImu()) {
    zeroEffortCommands();
    controller_->emergencyStop();
    controller_->getIDProblem()->invalidateExternalReferences();
    ros_wrapper_->publishSelectedTwist({});
    return controller_interface::return_type::ERROR;
  }

  if (zero_period || overrun) {
    if (idle) zeroEffortCommands();
    return controller_interface::return_type::OK;
  }
  zero_period_cycles_ = 0;

  devices_.writeToOutput(dt);
  ros_wrapper_->updateExternalReferences();
  controller_->getIDProblem()->setArmReferenceTime(time.nanoseconds());
  controller_->update(dt);
  const auto& efforts = controller_->getDesiredJointEfforts();
  if (!efforts.allFinite()) {
    zeroEffortCommands();
    controller_->emergencyStop();
    ros_wrapper_->publishSelectedTwist({});
    return controller_interface::return_type::ERROR;
  }
  for (std::size_t i = 0; i < joint_handles_.size(); ++i)
    joint_handles_[i].effort_command_.get().set_value(efforts(i + FLOATING_BASE_DOFS));

  ros_wrapper_->publishSelectedTwist(devices_.selectedCommand());
  ros_wrapper_->publish(time, period);
  captureOdometry(time);
  prev_time_ = time;
  have_previous_time_ = true;
  return controller_interface::return_type::OK;
}

void WolfController::captureOdometry(const rclcpp::Time& time)
{
  std::unique_lock<std::mutex> lock(odometry_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;
  const auto* estimator = controller_->getStateEstimator();
  const auto* model = controller_->getRobotModel();
  odometry_snapshot_.world_T_base.translation() = estimator->getGroundTruthBasePosition();
  odometry_snapshot_.world_T_base.linear() = estimator->getGroundTruthBaseOrientation().toRotationMatrix();
  odometry_snapshot_.odom_T_base = estimator->getFloatingBasePose();
  odometry_snapshot_.base_rotation_hf = model->getBaseRotationInHf();
  odometry_snapshot_.twist = estimator->getFloatingBaseTwist();
  odometry_snapshot_.height = estimator->getBaseHeightInBasefoot();
  odometry_snapshot_.yaw = model->getBaseYawInWorld();
  odometry_snapshot_.stamp = time.nanoseconds();
  ++odometry_snapshot_.sequence;
}

void WolfController::odomPublisher()
{
  RCLCPP_INFO(get_node()->get_logger(), "Start odomPublisher thread (rate=%.1f Hz)", odom_pub_rate_);

  // Create the following transformations:
  // odom --> base_footprint --> base --> base_stabilized
  //                   `--> world (available only if using ground truth)
  // odom: represents the floating base pose
  // base_footprint: check here https://www.ros.org/reps/rep-0120.html#base-footprint
  // world: ground truth

  Eigen::Affine3d world_T_base;
  Eigen::Affine3d odom_T_base;
  Eigen::Affine3d odom_T_basefoot;
  Eigen::Affine3d basefoot_T_world;
  Eigen::Affine3d basefoot_T_base;
  Eigen::Affine3d base_T_stabilized;
  Eigen::Vector3d tmp_v;
  double estimated_z;
  Eigen::Matrix3d tmp_R;

  const auto br = tf_broadcaster_;
  nav_msgs::msg::Odometry odom_msg;
  geometry_msgs::msg::TransformStamped basefoot_T_world_msg;
  geometry_msgs::msg::TransformStamped basefoot_T_base_msg;
  geometry_msgs::msg::TransformStamped odom_T_basefoot_msg;
  geometry_msgs::msg::TransformStamped base_T_stabilized_msg;
  const std::array<double, 6> default_pose_covariance = {1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-2};
  const std::array<double, 6> default_twist_covariance = {1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-2};

  const auto publishing_period = std::chrono::duration<double>(1.0 / odom_pub_rate_);
  std::uint64_t last_sequence = 0;

  const auto& base_link_frame = base_link_frame_;
  RCLCPP_INFO(
    get_node()->get_logger(),
    "TF frames: odom='%s%s' base_footprint='%s%s' base='%s%s' world='%s%s' base_stabilized='%s%s'",
    tf_prefix_.c_str(), ODOM_FRAME,
    tf_prefix_.c_str(), BASE_FOOTPRINT_FRAME,
    tf_prefix_.c_str(), base_link_frame.c_str(),
    tf_prefix_.c_str(), WORLD_FRAME_NAME,
    tf_prefix_.c_str(), BASE_STABILIZED_FRAME);

  while (!stopping_.load(std::memory_order_acquire))
  {
    {
      std::unique_lock<std::mutex> wait_lock(publisher_wait_mutex_);
      if (publisher_wakeup_.wait_for(wait_lock, publishing_period,
          [this] { return stopping_.load(std::memory_order_acquire); })) break;
    }
    OdometrySnapshot snapshot;
    {
      std::lock_guard<std::mutex> lock(odometry_mutex_);
      snapshot = odometry_snapshot_;
    }
    if (snapshot.sequence == last_sequence || snapshot.stamp <= 0) continue;
    last_sequence = snapshot.sequence;
    const rclcpp::Time t(snapshot.stamp, get_node()->get_clock()->get_clock_type());
    if (!snapshot.world_T_base.matrix().allFinite() || !snapshot.odom_T_base.matrix().allFinite() ||
        !snapshot.base_rotation_hf.allFinite() || !snapshot.twist.allFinite() ||
        !std::isfinite(snapshot.height) || !std::isfinite(snapshot.yaw)) continue;

    // Get base wrt the ground truth
    world_T_base = snapshot.world_T_base;

    // Get the estimated z of the base
    estimated_z = snapshot.height;

    // Create the tf transform between base_footprint -> world
    tmp_v = world_T_base.translation();
    tmp_v(2) = tmp_v(2) - estimated_z;
    rpyToRotTranspose(0.0, 0.0, snapshot.yaw, tmp_R);
    tmp_v = -tmp_R * tmp_v;
    basefoot_T_world.translation() = tmp_v;
    basefoot_T_world.linear() = tmp_R;

    // Set coordinates
    basefoot_T_world_msg = tf2::eigenToTransform(basefoot_T_world);
    // Set transform header
    basefoot_T_world_msg.header.frame_id = tf_prefix_ + BASE_FOOTPRINT_FRAME;
    basefoot_T_world_msg.child_frame_id = tf_prefix_ + WORLD_FRAME_NAME;
    basefoot_T_world_msg.header.stamp = t;
    br->sendTransform(basefoot_T_world_msg);

    // Create the tf transform between base_footprint -> base
    basefoot_T_base.linear() = snapshot.base_rotation_hf;
    basefoot_T_base.translation().x() = 0.0;
    basefoot_T_base.translation().y() = 0.0;
    basefoot_T_base.translation().z() = estimated_z;

    // Set coordinates
    basefoot_T_base_msg = tf2::eigenToTransform(basefoot_T_base);
    // Set transform header
    basefoot_T_base_msg.header.frame_id = tf_prefix_ + BASE_FOOTPRINT_FRAME;
    basefoot_T_base_msg.child_frame_id = tf_prefix_ + base_link_frame;
    basefoot_T_base_msg.header.stamp = t;
    br->sendTransform(basefoot_T_base_msg);

    // Create the tf transform between base -> base_stabilized
    base_T_stabilized.linear() = snapshot.base_rotation_hf.transpose();
    base_T_stabilized.translation().x() = 0.0;
    base_T_stabilized.translation().y() = 0.0;
    base_T_stabilized.translation().z() = 0.0;

    // Set coordinates
    base_T_stabilized_msg = tf2::eigenToTransform(base_T_stabilized);
    // Set transform header
    base_T_stabilized_msg.header.frame_id = tf_prefix_ + base_link_frame;
    base_T_stabilized_msg.child_frame_id = tf_prefix_ + BASE_STABILIZED_FRAME;
    base_T_stabilized_msg.header.stamp = t;
    br->sendTransform(base_T_stabilized_msg);

    if (publish_odom_msg_ || publish_odom_tf_)
    {
      odom_T_base = snapshot.odom_T_base;
      odom_T_basefoot = odom_T_base * basefoot_T_base.inverse();

      // Set coordinates
      odom_T_basefoot_msg = tf2::eigenToTransform(odom_T_basefoot);
      // Set transform header
      odom_T_basefoot_msg.header.frame_id = tf_prefix_ + ODOM_FRAME;
      odom_T_basefoot_msg.child_frame_id = tf_prefix_ + BASE_FOOTPRINT_FRAME;
      odom_T_basefoot_msg.header.stamp = t;

      if (publish_odom_tf_)
        br->sendTransform(odom_T_basefoot_msg);

      // Create the odom message
      odom_msg.header.stamp = t;
      odom_msg.header.frame_id = odom_T_basefoot_msg.header.frame_id;
      odom_msg.child_frame_id = odom_T_basefoot_msg.child_frame_id;
      odom_msg.pose.pose.position.x = odom_T_basefoot_msg.transform.translation.x;
      odom_msg.pose.pose.position.y = odom_T_basefoot_msg.transform.translation.y;
      odom_msg.pose.pose.position.z = odom_T_basefoot_msg.transform.translation.z;
      odom_msg.pose.pose.orientation = odom_T_basefoot_msg.transform.rotation;
      odom_msg.twist.twist = tf2::toMsg(snapshot.twist);
      odom_msg.pose.covariance.fill(0.0);
      odom_msg.twist.covariance.fill(0.0);
      for (size_t i = 0; i < default_pose_covariance.size(); ++i)
      {
        odom_msg.pose.covariance[i * 7] = default_pose_covariance[i];
        odom_msg.twist.covariance[i * 7] = default_twist_covariance[i];
      }

      if (publish_odom_msg_)
        odom_pub_->publish(odom_msg);
    }

  }
  RCLCPP_INFO(get_node()->get_logger(), "Stop odomPublisher thread");
}

} //namespace

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(wolf_controller::WolfController, controller_interface::ControllerInterface)
