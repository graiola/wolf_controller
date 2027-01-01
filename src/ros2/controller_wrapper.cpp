/**
 * @file controller.cpp
 * @author Gennaro Raiola
 * @date 24 April, 2023
 * @brief This file contains the controller wrapper for ROS
 */

// WoLF
#include <wolf_controller/controller_wrapper.h>
#include <wolf_controller_core/state_machine.h>

// System
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <random>
#include <string_view>


ControllerRosWrapper::ControllerRosWrapper(rclcpp_lifecycle::LifecycleNode::SharedPtr controller_node, wolf_controller::ControllerCore* const controller_ptr)
  : controller_(controller_ptr)
{
  try {
    initialize(controller_node);
  } catch (...) {
    // Services may already be visible to another executor thread when a later
    // endpoint fails to construct. Drain them before member destruction.
    active_.store(false, std::memory_order_release);
    completion_changed_.notify_all();
    callback_gate_->close();
    throw;
  }
}

void ControllerRosWrapper::initialize(const rclcpp_lifecycle::LifecycleNode::SharedPtr& controller_node)
{
  auto* const controller_ptr = controller_;
  // Init
  base_rpy_.fill(0.0);
  base_rpy_prev_.fill(0.0);

  // Set some ROS2 params
  if (!controller_node->has_parameter("robot_base_name"))
    controller_node->declare_parameter<std::string>("robot_base_name", controller_ptr->getRobotModel()->getBaseLinkName());
  else
    controller_node->set_parameter(rclcpp::Parameter("robot_base_name", controller_ptr->getRobotModel()->getBaseLinkName()));
  if (!controller_node->has_parameter("robot_foot_names"))
    controller_node->declare_parameter<std::vector<std::string>>("robot_foot_names", controller_ptr->getRobotModel()->getFootNames());
  else
    controller_node->set_parameter(rclcpp::Parameter("robot_foot_names", controller_ptr->getRobotModel()->getFootNames()));
  if (!controller_node->has_parameter("robot_arm_names"))
    controller_node->declare_parameter<std::vector<std::string>>("robot_arm_names", controller_ptr->getRobotModel()->getArmNames());
  else
    controller_node->set_parameter(rclcpp::Parameter("robot_arm_names", controller_ptr->getRobotModel()->getArmNames()));
  if (!controller_node->has_parameter("robot_imu_name"))
    controller_node->declare_parameter<std::string>("robot_imu_name", controller_ptr->getRobotModel()->getImuSensorName());
  else
    controller_node->set_parameter(rclcpp::Parameter("robot_imu_name", controller_ptr->getRobotModel()->getImuSensorName()));
  using CoupledObservation = wolf_msgs::msg::LocoManipulationObservation;
  if (!controller_node->has_parameter("mpc_contract_profile"))
    controller_node->declare_parameter<std::string>("mpc_contract_profile", "");
  const auto profile = controller_node->get_parameter("mpc_contract_profile").as_string();
  coupled_mpc_ = profile == CoupledObservation::PROFILE;
  if (coupled_mpc_) {
    // A replacement process must not accept buffered policies from a
    // preceding controller that started its lifecycle counter at zero.
    std::random_device entropy;
    std::uniform_int_distribution<std::uint64_t> epoch(1, std::numeric_limits<std::uint64_t>::max() / 2);
    coupled_epoch_.store(epoch(entropy), std::memory_order_relaxed);
  }
  if (!profile.empty() && !coupled_mpc_)
    throw std::invalid_argument("Unsupported MPC contract profile");
  const int contract_version = coupled_mpc_ ? CoupledObservation::VERSION : 2;
  if (!controller_node->has_parameter("mpc_contract_version"))
    controller_node->declare_parameter<int>("mpc_contract_version", contract_version);
  if (!controller_node->has_parameter("mpc_world_frame"))
    controller_node->declare_parameter<std::string>("mpc_world_frame", WORLD_FRAME_NAME);
  if (controller_node->get_parameter("mpc_contract_version").as_int() != contract_version ||
      controller_node->get_parameter("mpc_world_frame").as_string() != WORLD_FRAME_NAME)
    throw std::invalid_argument("The MPC transport requires the configured profile version in the world frame");

  // Defaults
  double default_duty_factor = 0.3;
  if (!controller_node->get_parameter("default_duty_factor", default_duty_factor))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_duty_factor given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_duty_factor);
  }

  double default_swing_frequency = 3.0; // [Hz]
  if (!controller_node->get_parameter("default_swing_frequency", default_swing_frequency))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_swing_frequency given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_swing_frequency);
  }

  double default_contact_threshold = 50.0; // [N]
  if (!controller_node->get_parameter("default_contact_threshold", default_contact_threshold))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_contact_threshold given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_contact_threshold);
  }

  double default_step_height = 0.05; // [m]
  if (!controller_node->get_parameter("default_step_height", default_step_height))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_step_height given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_step_height);
  }

  double max_step_height = 0.15; // [m]
  if (!controller_node->get_parameter("max_step_height", max_step_height))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No max_step_height given in namespace %s, using a max value of %f.",
                controller_node->get_namespace(), max_step_height);
  }

  double max_step_length = 0.5; // [m]
  if (!controller_node->get_parameter("max_step_length", max_step_length))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No max_step_length given in namespace %s, using a max value of %f.",
                controller_node->get_namespace(), max_step_length);
  }

  double default_step_reflex_contact_threshold = default_contact_threshold / 3.0; // [N]
  if (!controller_node->get_parameter("default_step_reflex_contact_threshold", default_step_reflex_contact_threshold))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_step_reflex_contact_threshold given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_step_reflex_contact_threshold);
  }

  double default_step_reflex_max_retraction = max_step_height / 2.0; // [m]
  if (!controller_node->get_parameter("default_step_reflex_max_retraction", default_step_reflex_max_retraction))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_step_reflex_max_retraction given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_step_reflex_max_retraction);
  }

  double max_base_height = 0.5; // [m]
  if (!controller_node->get_parameter("max_base_height", max_base_height))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No max_base_height given in namespace %s, using a max value of %f.",
                controller_node->get_namespace(), max_base_height);
  }

  double max_base_roll = 2 * M_PI; // [rad]
  if (!controller_node->get_parameter("max_base_roll", max_base_roll))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No max_base_roll given in namespace %s, using a max value of %f.",
                controller_node->get_namespace(), max_base_roll);
  }

  double max_base_pitch = 2 * M_PI; // [rad]
  if (!controller_node->get_parameter("max_base_pitch", max_base_pitch))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No max_base_pitch given in namespace %s, using a max value of %f.",
                controller_node->get_namespace(), max_base_pitch);
  }

  double min_base_roll = -2 * M_PI; // [rad]
  if (!controller_node->get_parameter("min_base_roll", min_base_roll))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No min_base_roll given in namespace %s, using a min value of %f.",
                controller_node->get_namespace(), min_base_roll);
  }

  double min_base_pitch = -2 * M_PI; // [rad]
  if (!controller_node->get_parameter("min_base_pitch", min_base_pitch))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No min_base_pitch given in namespace %s, using a min value of %f.",
                controller_node->get_namespace(), min_base_pitch);
  }

  // A scalar is the fallback; an explicitly configured axis takes precedence.
  // Axis defaults are NaN so auto-declaration cannot mask the scalar fallback.
  const auto velocity_limits = [&controller_node](const std::string& kind,
                                                  const std::array<std::string, 3>& axes) {
    const std::string prefix = "default_base_" + kind + "_velocity";
    double common = 0.5;
    controller_node->get_parameter(prefix, common);
    if (!std::isfinite(common) || common < 0.0)
      throw std::invalid_argument(prefix + " must be finite and non-negative");
    std::array<double, 3> limits{common, common, common};
    for (std::size_t i = 0; i < axes.size(); ++i) {
      double value = NAN;
      controller_node->get_parameter(prefix + "_" + axes[i], value);
      if (std::isnan(value)) continue;
      if (!std::isfinite(value) || value < 0.0)
        throw std::invalid_argument(prefix + "_" + axes[i] + " must be finite and non-negative");
      limits[i] = value;
    }
    return limits;
  };
  const auto linear_limits = velocity_limits("linear", {"x", "y", "z"});
  const auto angular_limits = velocity_limits("angular", {"roll", "pitch", "yaw"});
  const double default_base_linear_velocity_x = linear_limits[0];
  const double default_base_linear_velocity_y = linear_limits[1];
  const double default_base_linear_velocity_z = linear_limits[2];
  const double default_base_angular_velocity_roll = angular_limits[0];
  const double default_base_angular_velocity_pitch = angular_limits[1];
  const double default_base_angular_velocity_yaw = angular_limits[2];

  double default_friction_cones_mu = 0.7;
  if (!controller_node->get_parameter("default_friction_cones_mu", default_friction_cones_mu))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_friction_cones_mu given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_friction_cones_mu);
  }

  double default_cutoff_freq_gyroscope = 300.0; // [Hz]
  if (!controller_node->get_parameter("default_cutoff_freq_gyroscope", default_cutoff_freq_gyroscope))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_cutoff_freq_gyroscope given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_cutoff_freq_gyroscope);
  }

  double default_cutoff_freq_accelerometer = 300.0; // [Hz]
  if (!controller_node->get_parameter("default_cutoff_freq_accelerometer", default_cutoff_freq_accelerometer))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_cutoff_freq_accelerometer given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_cutoff_freq_accelerometer);
  }

  double default_cutoff_freq_qdot = 300.0; // [Hz]
  if (!controller_node->get_parameter("default_cutoff_freq_qdot", default_cutoff_freq_qdot))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_cutoff_freq_qdot given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_cutoff_freq_qdot);
  }

  bool require_measured_touchdown = false;
  controller_node->get_parameter("wpg_require_measured_touchdown", require_measured_touchdown);
  controller_->getGaitGenerator()->requireMeasuredTouchdown(require_measured_touchdown);
  controller_->getStateEstimator()->confirmModelContacts(require_measured_touchdown);
  if (!controller_node->has_parameter("powered_park"))
    controller_node->declare_parameter<bool>("powered_park", false);
  controller_->enablePoweredPark(controller_node->get_parameter("powered_park").as_bool());

  if (controller_->getRobotModel()->getNumberArms() > 0) {
    // Limit swing height and speed for a loaded Spot stance.
    double arm_swing_frequency = 3.0;
    double arm_step_height = 0.06;
    controller_node->get_parameter("arm_wpg_swing_frequency", arm_swing_frequency);
    controller_node->get_parameter("arm_wpg_step_height", arm_step_height);
    if (!std::isfinite(arm_swing_frequency) || arm_swing_frequency <= 0.0 || arm_swing_frequency > 6.0 ||
        !std::isfinite(arm_step_height) || arm_step_height <= 0.0 || arm_step_height > max_step_height) {
      throw std::invalid_argument("Invalid arm WPG swing frequency or step height");
    }
    default_swing_frequency = arm_swing_frequency;
    default_step_height = arm_step_height;
  }

  double default_push_recovery_sensibility = 0.0; // [0.0,1.0]
  if (!controller_node->get_parameter("default_push_recovery_sensibility", default_push_recovery_sensibility))
  {
    RCLCPP_WARN(controller_node->get_logger(), "No default_push_recovery_sensibility given in namespace %s, using a default value of %f.",
                controller_node->get_namespace(), default_push_recovery_sensibility);
  }

  bool activate_com_z = true;
  controller_node->get_parameter("activate_com_z", activate_com_z);
  controller_->getIDProblem()->activateComZ(activate_com_z);

  bool activate_postural = false;
  controller_node->get_parameter("activate_postural", activate_postural);
  controller_->getIDProblem()->activatePostural(activate_postural);

  bool activate_angular_momentum = true;
  controller_node->get_parameter("activate_angular_momentum", activate_angular_momentum);
  controller_->getIDProblem()->activateAngularMomentum(activate_angular_momentum);

  bool activate_joint_position_limits = false;
  controller_node->get_parameter("activate_joint_position_limits", activate_joint_position_limits);
  controller_->getIDProblem()->activateJointPositionLimits(activate_joint_position_limits);

  double regularization = 1e-3;
  controller_node->get_parameter("regularization", regularization);
  controller_->getIDProblem()->setRegularization(regularization);

  std::string qp_solver = "qpOASES";
  if (!controller_node->get_parameter("qp_solver", qp_solver))
  {
    RCLCPP_WARN(controller_node->get_logger(),
                "No qp_solver given in namespace %s, using default %s.",
                controller_node->get_namespace(), qp_solver.c_str());
  }
  if(!controller_->getIDProblem()->setSolverByName(qp_solver))
  {
    RCLCPP_WARN(controller_node->get_logger(),
                "Unknown qp_solver '%s'. Keeping default solver.",
                qp_solver.c_str());
  }

  double min_forces_weight = 0.0;
  controller_node->get_parameter("min_forces_weight", min_forces_weight);
  controller_->getIDProblem()->setForcesMinimizationWeight(min_forces_weight);

  double min_qddot_weight = 0.0;
  controller_node->get_parameter("min_qddot_weight", min_qddot_weight);
  controller_->getIDProblem()->setJointAccelerationMinimizationWeight(min_qddot_weight);

  std::string estimation_position_type;
  if (!controller_node->get_parameter("estimation_position_type", estimation_position_type)) {
    RCLCPP_WARN(controller_node->get_logger(), "No estimation_position_type given in namespace %s, using %s",
                controller_node->get_namespace(), controller_->getStateEstimator()->getPositionEstimationType().c_str());
  } else {
    controller_->getStateEstimator()->setPositionEstimationType(estimation_position_type);
  }

  std::string estimation_orientation_type;
  if (!controller_node->get_parameter("estimation_orientation_type", estimation_orientation_type)) {
    RCLCPP_WARN(controller_node->get_logger(), "No estimation_orientation_type given in namespace %s, using %s",
                controller_node->get_namespace(), controller_->getStateEstimator()->getOrientationEstimationType().c_str());
  } else {
    controller_->getStateEstimator()->setOrientationEstimationType(estimation_orientation_type);
  }

  controller_->getStateEstimator()->setContactThreshold(default_contact_threshold);


  // Gait Generator
  controller_->getGaitGenerator()->setSwingFrequency(default_swing_frequency);
  controller_->getGaitGenerator()->setDutyFactor(default_duty_factor);
  controller_->getGaitGenerator()->setStepReflexContactThreshold(default_step_reflex_contact_threshold);
  controller_->getGaitGenerator()->setStepReflexMaxRetraction(default_step_reflex_max_retraction);

  // Footholds planner
  controller_->getFootholdsPlanner()->setBaseLinearVelocityCmd(default_base_linear_velocity_x,default_base_linear_velocity_y,default_base_linear_velocity_z);
  controller_->getFootholdsPlanner()->setBaseAngularVelocityCmd(default_base_angular_velocity_roll,default_base_angular_velocity_pitch,default_base_angular_velocity_yaw);
  controller_->getFootholdsPlanner()->setStepHeight(default_step_height);
  controller_->getFootholdsPlanner()->setMaxStepHeight(max_step_height);
  controller_->getFootholdsPlanner()->setMaxStepLength(max_step_length);
  controller_->getFootholdsPlanner()->setMaxBaseHeight(max_base_height);
  controller_->getFootholdsPlanner()->setMaxBaseRoll(max_base_roll);
  controller_->getFootholdsPlanner()->setMaxBasePitch(max_base_pitch);
  controller_->getFootholdsPlanner()->setMinBaseRoll(min_base_roll);
  controller_->getFootholdsPlanner()->setMinBasePitch(min_base_pitch);
  controller_->getFootholdsPlanner()->setPushRecoverySensibility(default_push_recovery_sensibility);

  // ID problem
  controller_->getIDProblem()->setFrictionConesMu(default_friction_cones_mu);

  // Filters
  controller_->setCutoffFreqQdot(default_cutoff_freq_qdot);
  controller_->setCutoffFreqGyroscope(default_cutoff_freq_gyroscope);
  controller_->setCutoffFreqAccelerometer(default_cutoff_freq_accelerometer);

  // CMD interface
  controller_->setBaseLinearVelocityCmdX(default_base_linear_velocity_x);
  controller_->setBaseLinearVelocityCmdY(default_base_linear_velocity_y);
  controller_->setBaseLinearVelocityCmdZ(default_base_linear_velocity_z);
  controller_->setBaseAngularVelocityCmdRoll(default_base_angular_velocity_roll);
  controller_->setBaseAngularVelocityCmdPitch(default_base_angular_velocity_pitch);
  controller_->setBaseAngularVelocityCmdYaw(default_base_angular_velocity_yaw);

  bool activate_push_recovery = false;
  controller_node->get_parameter("activate_push_recovery", activate_push_recovery);
  controller_->getFootholdsPlanner()->startPushRecovery(activate_push_recovery);

  bool activate_step_reflex = false;
  controller_node->get_parameter("activate_step_reflex", activate_step_reflex);
  controller_->getGaitGenerator()->startStepReflex(activate_step_reflex);

  // Getting Kp and Kd gains
  // Legs
  Eigen::Vector3d Kp_leg, Kd_leg;
  Kp_leg = Kd_leg = Eigen::Vector3d::Ones();
  for (unsigned int i = 0; i < wolf_controller::_joints_prefix.size(); i++) {
    double Kp_leg_i, Kd_leg_i;
    if (!controller_node->get_parameter("gains.Kp_leg." + wolf_controller_utils::_joints_prefix[i], Kp_leg_i)) {
      RCLCPP_WARN(controller_node->get_logger(), "No default Kp_leg_%s gain given in the namespace: %s using 1.0 gain.",
                  wolf_controller::_joints_prefix[i].c_str(), controller_node->get_namespace());
      Kp_leg_i = 1.0;
    }
    if (!controller_node->get_parameter("gains.Kd_leg." + wolf_controller_utils::_joints_prefix[i], Kd_leg_i)) {
      RCLCPP_WARN(controller_node->get_logger(), "No default Kd_leg_%s gain given in the namespace: %s using 1.0 gain.",
                  wolf_controller::_joints_prefix[i].c_str(), controller_node->get_namespace());
      Kd_leg_i = 1.0;
    }
    // Invalid gains (missing/NaN/Inf/negative) fall back to 1.0.
    if (!std::isfinite(Kp_leg_i) || !std::isfinite(Kd_leg_i) || Kp_leg_i < 0.0 || Kd_leg_i < 0.0) {
      RCLCPP_WARN(controller_node->get_logger(), "Kp_leg and Kd_leg gains must be finite and non-negative.");
      Kp_leg_i = Kd_leg_i = 1.0;
    }
    Kp_leg(i) = Kp_leg_i;
    Kd_leg(i) = Kd_leg_i;
  }
  controller_ptr->getImpedance()->setLegsGains(Kp_leg, Kd_leg);

  // Arms
  if (controller_->getRobotModel()->getNumberArms() > 0) {
    unsigned int n_joint_arms = controller_->getRobotModel()->getLimbJointsIds(controller_->getRobotModel()->getArmNames()[0]).size();
    if (n_joint_arms > 0) {
      Eigen::VectorXd Kp_arm(n_joint_arms), Kd_arm(n_joint_arms);
      Kp_arm.setOnes();
      Kd_arm.setOnes();
      for (unsigned int i = 0; i < n_joint_arms; i++) {
        double Kp_arm_i, Kd_arm_i;
        if (!controller_node->get_parameter("gains.Kp_arm.j" + std::to_string(i), Kp_arm_i)) {
          RCLCPP_WARN(controller_node->get_logger(), "No default Kp_arm_j%s gain given in the namespace: %s using 1.0 gain.",
                      std::to_string(i).c_str(), controller_node->get_namespace());
          Kp_arm_i = 1.0;
        }
        if (!controller_node->get_parameter("gains.Kd_arm.j" + std::to_string(i), Kd_arm_i)) {
          RCLCPP_WARN(controller_node->get_logger(), "No default Kd_arm_j%s gain given in the namespace: %s using 1.0 gain.",
                      std::to_string(i).c_str(), controller_node->get_namespace());
          Kd_arm_i = 1.0;
        }
        // Invalid gains (missing/NaN/Inf/negative) fall back to 1.0.
        if (!std::isfinite(Kp_arm_i) || !std::isfinite(Kd_arm_i) || Kp_arm_i < 0.0 || Kd_arm_i < 0.0) {
          RCLCPP_WARN(controller_node->get_logger(), "Kp_arm and Kd_arm gains must be finite and non-negative.");
          Kp_arm_i = Kd_arm_i = 1.0;
        }
        Kp_arm(i) = Kp_arm_i;
        Kd_arm(i) = Kd_arm_i;
      }
      controller_ptr->getImpedance()->setArmsGains(Kp_arm, Kd_arm);
    }
  }

  // Real-time publishers
  // Contact forces
  unsigned int n_contacts = controller_->getRobotModel()->getContactNames().size();
  auto contact_forces_pub = controller_node->create_publisher<wolf_msgs::msg::ContactForces>("wolf_controller/contact_forces", rclcpp::QoS(4));
  contact_forces_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::ContactForces>>(contact_forces_pub);
  contact_forces_pub_->msg_.header.frame_id = WORLD_FRAME_NAME;
  contact_forces_pub_->msg_.name.resize(n_contacts);
  contact_forces_pub_->msg_.contact.resize(n_contacts);
  contact_forces_pub_->msg_.des_contact.resize(n_contacts);
  contact_forces_pub_->msg_.contact_positions.resize(n_contacts);
  contact_forces_pub_->msg_.contact_forces.resize(n_contacts);
  contact_forces_pub_->msg_.des_contact_forces.resize(n_contacts);

  // Foot holds
  unsigned int n_feet = controller_->getRobotModel()->getNumberLegs();
  auto foot_holds_pub = controller_node->create_publisher<wolf_msgs::msg::FootHolds>("wolf_controller/foot_holds", rclcpp::QoS(4));
  foot_holds_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::FootHolds>>(foot_holds_pub);
  foot_holds_pub_->msg_.header.frame_id = controller_ptr->getRobotModel()->getBaseLinkName();
  foot_holds_pub_->msg_.name.resize(n_feet);
  foot_holds_pub_->msg_.desired_foothold.resize(n_feet);
  foot_holds_pub_->msg_.virtual_foothold.resize(n_feet);

  // Terrain estimation
  const char* profile_support = std::getenv("WOLF_PROFILE_SUPPORT_SELECTION");
  if (profile_support && std::string_view(profile_support) == "1") {
    using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
    const auto publisher = controller_node->create_publisher<Diagnostics>(
      "wolf_controller/support_selection", rclcpp::QoS(4));
    support_selection_pub_ = std::make_shared<realtime_tools::RealtimePublisher<Diagnostics>>(publisher);
    using Pose = geometry_msgs::msg::PoseStamped;
    const auto waist_publisher = controller_node->create_publisher<Pose>(
      "wolf_controller/support_waist_reference", rclcpp::QoS(4));
    support_waist_reference_pub_ = std::make_shared<realtime_tools::RealtimePublisher<Pose>>(waist_publisher);
    support_waist_reference_pub_->msg_.header.frame_id = WORLD_FRAME_NAME;
    const auto* model = controller_->getRobotModel();
    const auto& arms = model->getArmNames();
    if (!arms.empty()) {
      using Efforts = sensor_msgs::msg::JointState;
      const auto efforts_publisher = controller_node->create_publisher<Efforts>(
        "wolf_controller/support_arm_effort_command", rclcpp::QoS(4));
      support_arm_effort_pub_ = std::make_shared<realtime_tools::RealtimePublisher<Efforts>>(efforts_publisher);
      auto& efforts = support_arm_effort_pub_->msg_;
      for (const auto& arm : arms) {
        for (const auto index : controller_->getRobotModel()->getLimbJointsIds(arm)) {
          support_arm_effort_indices_.push_back(index);
          efforts.name.push_back(controller_->getJointNames().at(index - FLOATING_BASE_DOFS));
          efforts.effort.push_back(0.0);
        }
      }
    }
    auto& status = support_selection_pub_->msg_.status.emplace_back();
    status.name = "WoLF inverse dynamics support selection";
    for (const auto& foot : controller_->getRobotModel()->getFootNames()) {
      auto& entry = status.values.emplace_back();
      entry.key = foot;
      entry.value = "0";
    }
  }

  auto terrain_estimation_pub = controller_node->create_publisher<wolf_msgs::msg::TerrainEstimation>("wolf_controller/terrain_estimation", rclcpp::QoS(4));
  terrain_estimation_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::TerrainEstimation>>(terrain_estimation_pub);
  terrain_estimation_pub_->msg_.header.frame_id = WORLD_FRAME_NAME;

  // Friction cones
  auto friction_cones_pub = controller_node->create_publisher<wolf_msgs::msg::FrictionCones>("wolf_controller/friction_cones", rclcpp::QoS(4));
  friction_cones_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::FrictionCones>>(friction_cones_pub);
  friction_cones_pub_->msg_.header.frame_id = controller_ptr->getRobotModel()->getBaseLinkName();
  friction_cones_pub_->msg_.foot_positions.resize(n_feet);
  friction_cones_pub_->msg_.cone_axis.resize(n_feet);
  friction_cones_pub_->msg_.mus.resize(n_feet);

  // Capture point
  auto capture_point_pub = controller_node->create_publisher<wolf_msgs::msg::CapturePoint>("wolf_controller/capture_point", rclcpp::QoS(4));
  capture_point_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::CapturePoint>>(capture_point_pub);
  capture_point_pub_->msg_.header.frame_id = WORLD_FRAME_NAME;
  capture_point_pub_->msg_.support_polygon.points.resize(N_LEGS);

  if (!controller_node->has_parameter("planner_twist_topic"))
    controller_node->declare_parameter<std::string>("planner_twist_topic", "wolf_planner/twist");
  const auto planner_topic = controller_node->get_parameter("planner_twist_topic").as_string();
  if (!planner_topic.empty()) {
    // This stop channel remains publishable during deactivation; other
    // diagnostics and observations follow the lifecycle publisher state.
    auto publisher = rclcpp::create_publisher<geometry_msgs::msg::Twist>(controller_node, planner_topic, rclcpp::QoS(1));
    selected_twist_pub_ = std::make_shared<realtime_tools::RealtimePublisher<geometry_msgs::msg::Twist>>(publisher);
  }

  // Controller state
  auto controller_state_pub = controller_node->create_publisher<wolf_msgs::msg::ControllerState>("wolf_controller/controller_state", rclcpp::QoS(4));
  controller_state_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::ControllerState>>(controller_state_pub);
  controller_state_pub_->msg_.states = controller_->getStateMachine()->getStatesAsString();
  controller_state_pub_->msg_.current_state = controller_->getStateMachine()->getStateAsString();
  controller_state_pub_->msg_.modes = controller_->getModesAsString();
  controller_state_pub_->msg_.current_mode = controller_->getModeAsString();

  // Resolve model indices once for the configured centroidal observation.
  using namespace wolf_controller::mpc_contract;
  auto* model = controller_->getRobotModel();
  const auto string_list = [&controller_node](const std::string& name,
                                             const std::vector<std::string>& fallback) {
    if (!controller_node->has_parameter(name))
      controller_node->declare_parameter<std::vector<std::string>>(name, fallback);
    return controller_node->get_parameter(name).as_string_array();
  };
  try {
    if ((!coupled_mpc_ && model->getNumberArms() != 0) || (coupled_mpc_ && model->getNumberArms() != 1))
      throw std::invalid_argument("The robot arm configuration does not match the selected MPC contract");
    if (!std::isfinite(model->getMass()) || model->getMass() <= 0.0)
      throw std::invalid_argument("MPC requires a positive finite robot mass");
    const auto contact_defaults = controller_node->has_parameter("mpc_contact_names")
        ? std::vector<std::string>{} : canonicalLegOrder(model->getFootNames());
    mpc_contact_names_ = string_list("mpc_contact_names", contact_defaults);
    if (mpc_contact_names_.size() != kContactCount || !uniqueNames(mpc_contact_names_))
      throw std::invalid_argument("mpc_contact_names must contain four distinct LF,LH,RF,RH feet");
    for (const auto& name : mpc_contact_names_)
      if (std::find(model->getFootNames().begin(), model->getFootNames().end(), name) == model->getFootNames().end())
        throw std::invalid_argument("Unknown MPC foot: " + name);

    std::vector<std::string> joint_defaults;
    if (!controller_node->has_parameter("mpc_joint_names")) {
      if (coupled_mpc_) {
        joint_defaults = {"kinova_joint_1", "kinova_joint_2", "kinova_joint_3", "kinova_joint_4"};
      }
      for (const auto& leg : canonicalLegOrder(model->getLegNames())) {
        for (const auto index : model->getLimbJointsIds(leg)) {
          const auto& names = model->getJointNames();
          const auto name = std::find_if(names.begin(), names.end(), [model, index](const std::string& value) {
            return model->getJointIndex(value) == static_cast<int>(index);
          });
          if (name == names.end())
            throw std::invalid_argument("MPC leg joint index is absent from the model");
          joint_defaults.push_back(*name);
        }
      }
    }
    const auto joint_names = string_list("mpc_joint_names", joint_defaults);
    const auto joint_count = coupled_mpc_ ? wolf_wbid::IDProblem::CoupledReference::actuatorCount : kJointCount;
    if (joint_names.size() != joint_count || !uniqueNames(joint_names))
      throw std::invalid_argument("mpc_joint_names must contain every actuator in planner order");
    std::vector<unsigned int> leg_joint_indices;
    for (const auto& leg : model->getLegNames()) {
      const auto& indices = model->getLimbJointsIds(leg);
      leg_joint_indices.insert(leg_joint_indices.end(), indices.begin(), indices.end());
    }
    if (coupled_mpc_) {
      const auto& arm = model->getLimbJointsIds(model->getArmNames().front());
      leg_joint_indices.insert(leg_joint_indices.end(), arm.begin(), arm.end());
      if (leg_joint_indices.size() != joint_count ||
          model->getJointNum() != FLOATING_BASE_DOFS + joint_count ||
          std::any_of(joint_names.begin(), joint_names.begin() + 4, [](const auto& name) {
            return name != "kinova_joint_1" && name != "kinova_joint_2" &&
                   name != "kinova_joint_3" && name != "kinova_joint_4";
          }))
        throw std::invalid_argument("The coupled profile requires the four Kinova joints before the leg joints");
    }
    mpc_joint_indices_.resize(joint_count);
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
      const int index = model->getJointIndex(joint_names[i]);
      if (index < FLOATING_BASE_DOFS || index >= static_cast<int>(model->getJointNum()) ||
          std::find(leg_joint_indices.begin(), leg_joint_indices.end(), static_cast<unsigned int>(index)) == leg_joint_indices.end())
        throw std::invalid_argument("Unknown or invalid MPC joint: " + joint_names[i]);
      mpc_joint_indices_[i] = static_cast<std::size_t>(index);
    }
    if (coupled_mpc_) {
      auto publisher = controller_node->create_publisher<CoupledObservation>(
          "wolf_controller/loco_manipulation/observation", rclcpp::QoS(1));
      coupled_observation_pub_ = std::make_shared<realtime_tools::RealtimePublisher<CoupledObservation>>(publisher);
      auto& msg = coupled_observation_pub_->msg_;
      msg.header.frame_id = WORLD_FRAME_NAME;
      msg.profile = CoupledObservation::PROFILE;
      msg.version = CoupledObservation::VERSION;
      msg.observation.state.value.resize(12 + joint_count);
      msg.observation.input.value.resize(kForceCount + joint_count);
    } else {
      auto publisher = controller_node->create_publisher<wolf_msgs::msg::MpcObservation>(
          "wolf_controller/mpc_observation", rclcpp::QoS(1));
      mpc_observation_pub_ = std::make_shared<realtime_tools::RealtimePublisher<wolf_msgs::msg::MpcObservation>>(publisher);
      mpc_observation_pub_->msg_.state.value.resize(kStateSize);
      mpc_observation_pub_->msg_.input.value.resize(kInputSize);
    }
  } catch (const std::exception& error) {
    // A robot without the centroidal MPC contract may still use the normal WPG.
    RCLCPP_WARN(controller_node->get_logger(), "MPC observation disabled: %s", error.what());
  }

  if (!controller_node->has_parameter("mpc_contact_reference_timeout"))
    controller_node->declare_parameter<double>("mpc_contact_reference_timeout", 0.25);
  contact_reference_timeout_ = controller_node->get_parameter("mpc_contact_reference_timeout").as_double();
  if (!std::isfinite(contact_reference_timeout_) || contact_reference_timeout_ <= 0.0)
    throw std::invalid_argument("mpc_contact_reference_timeout must be finite and positive");
  mpc_parameters_callback_ = controller_node->add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto& parameter : parameters) {
          const auto& name = parameter.get_name();
          if (name == "mpc_contract_version" || name == "mpc_contract_profile" || name == "mpc_world_frame" ||
              name == "mpc_joint_names" || name == "mpc_contact_names" ||
              name == "mpc_contact_reference_timeout") {
            result.successful = false;
            result.reason = "The MPC contract is fixed while the controller is configured";
            break;
          }
        }
        return result;
      });
  contact_reference_.initRT(ContactReference{});
  const auto feet = model->getFootNames();
  contact_reference_sub_ = controller_node->create_subscription<wolf_msgs::msg::ContactForces>(
      "wolf_controller/reference/contacts", rclcpp::QoS(1),
      [this, gate = callback_gate_, feet, logger = controller_node->get_logger()](wolf_msgs::msg::ContactForces::ConstSharedPtr msg) {
        auto lease = gate->enter();
        if (!lease) return;
        if (!active_.load(std::memory_order_acquire)) return;
        ContactReference reference;
        reference.generation = reference_generation_.load(std::memory_order_acquire);
        if (!reorderContacts(feet, msg->name, msg->des_contact, reference.states)) {
          RCLCPP_WARN(logger, "Rejected invalid MPC contact reference");
          return;
        }
        reference.received = std::chrono::steady_clock::now();
        reference.valid = true;
        contact_reference_.writeFromNonRT(reference);
      });
  if (coupled_observation_pub_) {
    coupled_policy_.initRT(CoupledPolicySample{});
    const auto joint_names = controller_node->get_parameter("mpc_joint_names").as_string_array();
    std::array<urdf::JointConstSharedPtr, 4> arm_joints;
    for (std::size_t arm = 0; arm < arm_joints.size(); ++arm) {
      auto joint = model->getUrdf().getJoint(joint_names[arm]);
      if (!joint || !joint->limits || !std::isfinite(joint->limits->velocity) || joint->limits->velocity <= 0.0 ||
          (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS) ||
          (joint->type == urdf::Joint::REVOLUTE &&
           (!std::isfinite(joint->limits->lower) || !std::isfinite(joint->limits->upper) ||
            joint->limits->lower >= joint->limits->upper))) {
        throw std::invalid_argument("Invalid URDF joint limits for coupled actuator " + joint_names[arm]);
      }
      arm_joints[arm] = std::move(joint);
    }
    std::array<std::size_t, kContactCount> model_foot_indices{};
    for (std::size_t i = 0; i < model_foot_indices.size(); ++i) {
      model_foot_indices[i] = std::find(feet.begin(), feet.end(), mpc_contact_names_[i]) - feet.begin();
    }
    coupled_policy_sub_ = controller_node->create_subscription<wolf_msgs::msg::LocoManipulationPolicy>(
        "wolf_controller/loco_manipulation/policy", rclcpp::QoS(1),
        [this, gate = callback_gate_, clock = controller_node->get_clock(), model_foot_indices, arm_joints](
            wolf_msgs::msg::LocoManipulationPolicy::ConstSharedPtr message) {
          auto lease = gate->enter();
          if (!lease || !active_.load(std::memory_order_acquire) ||
              observed_state_.load(std::memory_order_acquire) != wolf_controller::StateMachine::ACTIVE) return;
          const auto epoch = coupled_epoch_.load(std::memory_order_acquire);
          if (message->version != CoupledObservation::VERSION || message->profile != CoupledObservation::PROFILE ||
              message->header.frame_id != WORLD_FRAME_NAME || message->epoch != epoch ||
              message->sequence == 0 || (last_coupled_policy_epoch_ == epoch &&
                                         message->sequence <= last_coupled_policy_sequence_)) return;
          if (message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1'000'000'000u) return;
          const auto age = (clock->now() - rclcpp::Time(message->header.stamp, clock->get_clock_type())).seconds();
          if (age < 0.0 || age > contact_reference_timeout_) return;
          const auto vector = [](const auto& value) { return Eigen::Vector3d(value.x, value.y, value.z); };
          const auto& orientation = message->base_pose.orientation;
          Eigen::Quaterniond rotation(orientation.w, orientation.x, orientation.y, orientation.z);
          if (!rotation.coeffs().allFinite() || std::abs(rotation.squaredNorm() - 1.0) > 1e-5) return;
          CoupledPolicySample sample;
          auto& reference = sample.reference;
          reference.base_pose.linear() = rotation.normalized().toRotationMatrix();
          reference.base_pose.translation() = vector(message->base_pose.position);
          reference.base_velocity.head<3>() = vector(message->base_twist.linear);
          reference.base_velocity.tail<3>() = vector(message->base_twist.angular);
          if (!reference.base_pose.translation().allFinite() || !reference.base_velocity.allFinite()) return;
          for (std::size_t i = 0; i < model_foot_indices.size(); ++i) {
            const auto index = model_foot_indices[i];
            reference.foot_position[index] = vector(message->foot_position[i]);
            reference.foot_velocity[index] = vector(message->foot_velocity[i]);
            reference.contact_force[index] = vector(message->contact_force[i]);
            reference.contact[index] = message->contact[i];
            if (!reference.foot_position[index].allFinite() || !reference.foot_velocity[index].allFinite() ||
                !reference.contact_force[index].allFinite()) return;
            if (!reference.contact[index]) reference.contact_force[index].setZero();
          }
          for (std::size_t arm = 0; arm < arm_joints.size(); ++arm) {
            const auto& joint = arm_joints[arm];
            const double position = message->joint_position[arm];
            const double velocity = message->joint_velocity[arm];
            if (std::abs(velocity) > joint->limits->velocity ||
                (joint->type == urdf::Joint::REVOLUTE &&
                 (position < joint->limits->lower || position > joint->limits->upper))) return;
          }
          for (std::size_t i = 0; i < mpc_joint_indices_.size(); ++i) {
            const auto index = mpc_joint_indices_[i] - FLOATING_BASE_DOFS;
            reference.joint_position[index] = message->joint_position[i];
            reference.joint_velocity[index] = message->joint_velocity[i];
          }
          if (!reference.joint_position.allFinite() || !reference.joint_velocity.allFinite()) return;
          sample.received = std::chrono::steady_clock::now();
          sample.epoch = epoch;
          sample.valid = true;
          coupled_policy_.writeFromNonRT(sample);
          last_coupled_policy_epoch_ = epoch;
          last_coupled_policy_sequence_ = message->sequence;
        });
  }
  controller_->getRobotModel()->getJointPosition(tmp_vectorXd_);


  if (!controller_node->has_parameter("service_completion_timeout"))
    controller_node->declare_parameter<double>("service_completion_timeout", 60.0);
  service_completion_timeout_ = controller_node->get_parameter("service_completion_timeout").as_double();
  if (!std::isfinite(service_completion_timeout_) || service_completion_timeout_ <= 0.0)
    throw std::invalid_argument("service_completion_timeout must be finite and positive");
  services_callback_group_ = controller_node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  std::string service_ns = "wolf_controller";

  // ROS services
  switch_control_mode_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/switch_control_mode",
        guardedCallback(&ControllerRosWrapper::switchControlModeCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  set_control_mode_ = controller_node->create_service<wolf_msgs::srv::String>(
        service_ns+"/set_control_mode",
        guardedCallback(&ControllerRosWrapper::setControlModeCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  switch_gait_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/switch_gait",
        guardedCallback(&ControllerRosWrapper::switchGaitCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  switch_posture_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/switch_posture",
        guardedCallback(&ControllerRosWrapper::switchPostureCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  stand_up_srv_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/stand_up",
        guardedCallback(&ControllerRosWrapper::standUpCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  stand_down_srv_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/stand_down",
        guardedCallback(&ControllerRosWrapper::standDownCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  emergency_stop_srv_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/emergency_stop",
        guardedCallback(&ControllerRosWrapper::emergencyStopCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  reset_base_srv_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/reset_base",
        guardedCallback(&ControllerRosWrapper::resetBaseCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  decrease_step_height_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/decrease_step_height",
        guardedCallback(&ControllerRosWrapper::decreaseStepHeightCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  increase_step_height_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/increase_step_height",
        guardedCallback(&ControllerRosWrapper::increaseStepHeightCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  set_step_height_ = controller_node->create_service<wolf_msgs::srv::Float32>(
        service_ns+"/set_step_height",
        guardedCallback(&ControllerRosWrapper::setStepHeightCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  activate_push_recovery_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/activate_push_recovery",
        guardedCallback(&ControllerRosWrapper::activatePushRecoveryCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  activate_step_reflex_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/activate_step_reflex",
        guardedCallback(&ControllerRosWrapper::activateStepReflexCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  increase_swing_frequency_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/increase_swing_frequency",
        guardedCallback(&ControllerRosWrapper::increaseSwingFrequencyCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  decrease_swing_frequency_ = controller_node->create_service<std_srvs::srv::Trigger>(
        service_ns+"/decrease_swing_frequency",
        guardedCallback(&ControllerRosWrapper::decreaseSwingFrequencyCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  set_swing_frequency_ = controller_node->create_service<wolf_msgs::srv::Float32>(
        service_ns+"/set_swing_frequency",
        guardedCallback(&ControllerRosWrapper::setSwingFrequencyCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

  set_duty_factor_ = controller_node->create_service<wolf_msgs::srv::Float32>(
        service_ns+"/set_duty_factor",
        guardedCallback(&ControllerRosWrapper::setDutyFactorCB),
        rmw_qos_profile_services_default, services_callback_group_
        );

}

ControllerRosWrapper::~ControllerRosWrapper()
{
  active_.store(false, std::memory_order_release);
  reference_generation_.fetch_add(1, std::memory_order_acq_rel);
  completion_changed_.notify_all();
  callback_gate_->close();
}

// Setters enqueue bounded requests; posture/reset services additionally wait for
// their observed completion with a deadline. Callbacks never mutate the core.
bool ControllerRosWrapper::enqueue(CommandType type, double value)
{
  const auto generation = reference_generation_.load(std::memory_order_acquire);
  return active_.load(std::memory_order_acquire) && commands_.push({type, value, 0, 0, generation});
}

bool ControllerRosWrapper::completeOperation(CommandType type, TriggerResponse::SharedPtr response)
{
  // Conflicting posture transitions must not race each other. Other callback
  // group members, including emergency stop, remain runnable while this waits.
  std::unique_lock<std::mutex> operation_lock(operation_mutex_, std::try_to_lock);
  if (!operation_lock.owns_lock() || !active_.load(std::memory_order_acquire)) {
    response->success = false;
    response->message = "Controller inactive or another transition is in progress";
    return false;
  }
  // A request reported rejected during a fault must never remain queued for
  // later application after IDLE. Runtime faults still invalidate generations
  // and interrupt operations admitted before the fault became observable.
  const auto current_state = observed_state_.load(std::memory_order_acquire);
  if (current_state == wolf_controller::StateMachine::ANOMALY) {
    response->success = false;
    response->message = "Controller fault active; wait for IDLE before requesting a transition";
    return false;
  }
  if (type == CommandType::ResetBase && coupled_mpc_ &&
      (observed_mode_.load(std::memory_order_acquire) == wolf_controller::ControllerCore::EXT ||
       requested_mode_.load(std::memory_order_acquire) == wolf_controller::ControllerCore::EXT)) {
    response->success = false;
    response->message = "Stand down and stand up to return to WPG Cartesian control";
    return false;
  }
  if (type == CommandType::StandUp && current_state == wolf_controller::StateMachine::IDLE &&
      controller_->getRobotModel()->getNumberArms() > 0 && !controller_->armJointsClearOfStops()) {
    response->success = false;
    response->message = "Stand-up requires measured arm joints clear of their mechanical stops";
    return false;
  }
  const auto generation = reference_generation_.load(std::memory_order_acquire);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(service_completion_timeout_));
  const auto id = ++operation_sequence_;
  const auto deadline_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline.time_since_epoch()).count();
  if (!commands_.push({type, 0.0, id, deadline_ns, generation})) {
    response->success = false;
    response->message = "Controller command queue full";
    return false;
  }
  const bool require_park = type == CommandType::StandDown && controller_->poweredParkEnabled() &&
                           current_state != wolf_controller::StateMachine::IDLE;
  const auto reached_target = [this, type, id, require_park] {
    if (completed_operation_.load(std::memory_order_acquire) < id) return false;
    const auto state = observed_state_.load(std::memory_order_acquire);
    if (type == CommandType::StandUp) return state == wolf_controller::StateMachine::ACTIVE;
    if (type == CommandType::StandDown) {
      return require_park ? state == wolf_controller::StateMachine::PARKED :
          state == wolf_controller::StateMachine::IDLE || state == wolf_controller::StateMachine::PARKED;
    }
    return observed_mode_.load() != wolf_controller::ControllerCore::RESET &&
      requested_mode_.load() != wolf_controller::ControllerCore::RESET;
  };
  const auto interrupted = [this, generation] {
    return !active_.load(std::memory_order_acquire) ||
      reference_generation_.load(std::memory_order_acquire) != generation ||
      observed_state_.load(std::memory_order_acquire) == wolf_controller::StateMachine::ANOMALY;
  };
  // The control thread only writes atomics and notifies; it must not acquire an
  // executor mutex. Short bounded waits also cover notifications that occur
  // between the predicate check and wait, without delaying completion for 60 s.
  std::unique_lock<std::mutex> completion_lock(completion_mutex_);
  while (!interrupted() && !reached_target() && std::chrono::steady_clock::now() < deadline)
    completion_changed_.wait_until(completion_lock,
      std::min(deadline, std::chrono::steady_clock::now() + std::chrono::milliseconds(20)));
  const bool signaled = interrupted() || reached_target();
  response->success = !interrupted() && reached_target();
  if (!signaled) emergency_stop_requested_.store(true, std::memory_order_release);
  response->message = response->success ? "Transition completed" :
    (signaled ? "Transition interrupted by lifecycle change or controller fault" : "Transition timed out; stop requested");
  return response->success;
}

bool ControllerRosWrapper::mpcReady() const
{
  const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  const auto last = last_cycle_ns_.load(std::memory_order_acquire);
  return active_.load(std::memory_order_acquire) && mpc_ready_.load(std::memory_order_acquire) &&
    last > 0 && now >= last && (now - last) * 1e-9 <= contact_reference_timeout_;
}

bool ControllerRosWrapper::increaseSwingFrequencyCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::IncreaseSwing);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::decreaseSwingFrequencyCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::DecreaseSwing);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::activatePushRecoveryCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::PushRecovery);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::activateStepReflexCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::StepReflex);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::increaseStepHeightCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::IncreaseHeight);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::decreaseStepHeightCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::DecreaseHeight);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::switchGaitCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::SwitchGait);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::switchPostureCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  res->success = enqueue(CommandType::SwitchPosture);
  res->message = res->success ? "Request accepted; observe controller_state for completion" : "Controller inactive or command queue full";
  return res->success;
}

bool ControllerRosWrapper::resetBaseCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  return completeOperation(CommandType::ResetBase, res);
}

bool ControllerRosWrapper::standUpCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  return completeOperation(CommandType::StandUp, res);
}

bool ControllerRosWrapper::standDownCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  return completeOperation(CommandType::StandDown, res);
}

bool ControllerRosWrapper::setSwingFrequencyCB(const Float32Request::SharedPtr req, Float32Response::SharedPtr res)
{
  res->success = std::isfinite(req->data) && req->data > 0.0 && enqueue(CommandType::SetSwing, req->data);
  return res->success;
}

bool ControllerRosWrapper::setDutyFactorCB(const Float32Request::SharedPtr req, Float32Response::SharedPtr res)
{
  res->success = std::isfinite(req->data) && req->data >= 0.0 && req->data <= 1.0 && enqueue(CommandType::SetDuty, req->data);
  return res->success;
}

bool ControllerRosWrapper::setStepHeightCB(const Float32Request::SharedPtr req, Float32Response::SharedPtr res)
{
  res->success = std::isfinite(req->data) && req->data >= 0.0 && enqueue(CommandType::SetHeight, req->data);
  return res->success;
}

bool ControllerRosWrapper::switchControlModeCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  const bool to_mpc = requested_mode_.load(std::memory_order_acquire) == wolf_controller::ControllerCore::WPG;
  if (coupled_mpc_ && !to_mpc) {
    res->success = false;
    res->message = "Stand down and stand up to return to WPG Cartesian control";
    return false;
  }
  res->success = (!to_mpc || mpcReady()) && enqueue(to_mpc ? CommandType::Mpc : CommandType::Wpg);
  res->message = res->success ? "Mode request accepted" : "Controller inactive or MPC references not ready";
  return res->success;
}

bool ControllerRosWrapper::setControlModeCB(const StringRequest::SharedPtr req, StringResponse::SharedPtr res)
{
  res->success = false;
  const bool coupled_session = coupled_mpc_ &&
      (observed_mode_.load(std::memory_order_acquire) == wolf_controller::ControllerCore::EXT ||
       requested_mode_.load(std::memory_order_acquire) == wolf_controller::ControllerCore::EXT);
  if (!coupled_session && req->data == "WPG") res->success = enqueue(CommandType::Wpg);
  if (!coupled_session && req->data == "RESET") res->success = enqueue(CommandType::ResetBase);
  if ((!coupled_mpc_ && (req->data == "MPC" || req->data == "EXT")) ||
      (coupled_mpc_ && req->data == "LOCO_MANIPULATION"))
    res->success = mpcReady() && enqueue(CommandType::Mpc);
  return res->success;
}

bool ControllerRosWrapper::emergencyStopCB(const TriggerRequest::SharedPtr, TriggerResponse::SharedPtr res)
{
  // Emergency stop bypasses a full command queue, and is consumed before all
  // other commands on the next controller cycle.
  emergency_stop_requested_.store(true, std::memory_order_release);
  res->success = true;
  res->message = "Emergency stop accepted";
  return true;
}

void ControllerRosWrapper::setActive(bool active)
{
  active_.store(false, std::memory_order_release);
  completion_changed_.notify_all();
  reference_generation_.fetch_add(1, std::memory_order_acq_rel);
  if (coupled_mpc_) coupled_epoch_.fetch_add(1, std::memory_order_acq_rel);
  contact_reference_.writeFromNonRT(ContactReference{});
  contact_reference_adopted_.store(false);
  mpc_ready_.store(false);
  last_cycle_ns_.store(0);
  commands_.clear();
  controller_->getIDProblem()->invalidateExternalReferences();
  controller_->selectControlMode("WPG");
  requested_mode_.store(wolf_controller::ControllerCore::WPG);
  publishSelectedTwist({});
  active_.store(active, std::memory_order_release);
}

void ControllerRosWrapper::applyEmergencyStop()
{
  controller_->emergencyStop();
  controller_->selectControlMode("WPG");
  controller_->getIDProblem()->invalidateExternalReferences();
  reference_generation_.fetch_add(1, std::memory_order_acq_rel);
  contact_reference_adopted_.store(false);
  mpc_ready_.store(false);
  // An operation waiting for completion must observe interruption even when
  // the core transitions through ANOMALY back to IDLE within this same tick.
  completion_changed_.notify_all();
}

void ControllerRosWrapper::applyCommands()
{
  const bool emergency = emergency_stop_requested_.exchange(false, std::memory_order_acq_rel);
  if (emergency) applyEmergencyStop();
  Command command;
  for (std::size_t count = 0; count < 32 && commands_.tryPop(command); ++count) {
    if (emergency) continue;
    if (command.generation != reference_generation_.load(std::memory_order_acquire)) continue;
    if (command.deadline_ns > 0) {
      const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now >= command.deadline_ns) continue;
      applied_operation_ = command.operation;
    }
    switch (command.type) {
      case CommandType::IncreaseSwing: controller_->getGaitGenerator()->increaseSwingFrequency(); break;
      case CommandType::DecreaseSwing: controller_->getGaitGenerator()->decreaseSwingFrequency(); break;
      case CommandType::SetSwing: controller_->setSwingFrequency(command.value); break;
      case CommandType::SetDuty: controller_->setDutyFactor(command.value); break;
      case CommandType::PushRecovery: controller_->getFootholdsPlanner()->togglePushRecovery(); break;
      case CommandType::StepReflex: controller_->getGaitGenerator()->toggleStepReflex(); break;
      case CommandType::SetHeight: controller_->getFootholdsPlanner()->setStepHeight(command.value); break;
      case CommandType::IncreaseHeight: controller_->getFootholdsPlanner()->increaseStepHeight(); break;
      case CommandType::DecreaseHeight: controller_->getFootholdsPlanner()->decreaseStepHeight(); break;
      case CommandType::Wpg:
        if (!coupled_mpc_ || controller_->getRequestedControlMode() != wolf_controller::ControllerCore::EXT)
          controller_->selectControlMode("WPG");
        break;
      case CommandType::Mpc:
        if (mpcReady() && (coupled_mpc_ ? controller_->getIDProblem()->hasCoupledReference()
                                      : controller_->getIDProblem()->externalMpcReferencesReady(contact_reference_timeout_)))
          controller_->selectControlMode("EXT");
        break;
      case CommandType::ResetBase:
        if (!coupled_mpc_ || controller_->getRequestedControlMode() != wolf_controller::ControllerCore::EXT)
          controller_->resetBase();
        break;
      case CommandType::SwitchGait: controller_->switchGait(); break;
      case CommandType::SwitchPosture: controller_->switchPosture(); break;
      case CommandType::StandUp: controller_->selectPosture("UP"); break;
      case CommandType::StandDown: controller_->selectPosture("DOWN"); break;
    }
  }
  requested_mode_.store(controller_->getRequestedControlMode(), std::memory_order_release);
}

void ControllerRosWrapper::publishSelectedTwist(const std::array<double, 6>& command)
{
  if (!selected_twist_pub_ || !selected_twist_pub_->trylock()) return;
  auto& msg = selected_twist_pub_->msg_;
  msg = geometry_msgs::msg::Twist{};
  if (active_.load(std::memory_order_acquire) &&
      controller_->getStateMachine()->getCurrentState() == wolf_controller::StateMachine::ACTIVE &&
      (!coupled_mpc_ || controller_->getPosture() != wolf_controller::ControllerCore::DOWN) &&
      std::all_of(command.begin(), command.end(), [](double v) { return std::isfinite(v); })) {
    msg.linear.x = command[0]; msg.linear.y = command[1]; msg.linear.z = command[2];
    msg.angular.x = command[3]; msg.angular.y = command[4]; msg.angular.z = command[5];
  }
  selected_twist_pub_->unlockAndPublish();
}

void ControllerRosWrapper::updateExternalReferences()
{
  if (!active_.load(std::memory_order_acquire)) return;
  applyCommands();
  last_cycle_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count(), std::memory_order_release);
  mpc_ready_.store(false, std::memory_order_release);
  if (coupled_mpc_) {
    updateCoupledReference();
    return;
  }
  if (!mpc_observation_pub_ && controller_->getRobotModel()->getNumberArms() != 0) return;
  const bool active = controller_->getStateMachine()->getCurrentState() == wolf_controller::StateMachine::ACTIVE;
  const bool external = active && controller_->getControlMode() == wolf_controller::ControllerCore::EXT;
  const bool pending_external = active && controller_->getRequestedControlMode() == wolf_controller::ControllerCore::EXT;
  if (!external)
    contact_watchdog_stopped_ = false;
  if (contact_watchdog_stopped_)
    return;
  const auto* reference = contact_reference_.readFromRT();
  if (!reference->valid || reference->generation != reference_generation_.load()) {
    if (external) applyEmergencyStop();
    else if (pending_external) controller_->selectControlMode("WPG");
    return;
  }
  const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - reference->received).count();
  using wolf_controller::mpc_contract::WatchdogAction;
  const bool contacts_fresh = !wolf_controller::mpc_contract::contactReferenceExpired(
      true, reference->valid, age, contact_reference_timeout_);
  const auto action = wolf_controller::mpc_contract::referenceWatchdogAction(
      external, pending_external, reference->valid, contacts_fresh,
      controller_->getIDProblem()->externalMpcReferencesReady(contact_reference_timeout_));
  if (action != WatchdogAction::None) {
    controller_->selectControlMode("WPG");
    if (action == WatchdogAction::StopActive) {
      contact_watchdog_stopped_ = true;
      // Existing emergency stop enters ANOMALY immediately. Merely requesting
      // WPG can wait forever for all feet to contact after a planner failure.
      applyEmergencyStop();
    }
    // A pending EXT request can wait for foot contact. Cancel it before the
    // core update if the prepared reference set expires while still in WPG.
    contact_reference_adopted_ = false;
    controller_->getIDProblem()->clearPlannedContactStates();
    return;
  }
  if (age <= contact_reference_timeout_) {
    controller_->getIDProblem()->setPlannedContactStates(reference->states);
    // The service must observe actual controller-thread adoption, not only a
    // valid pending non-RT buffer that the RT try-lock has not consumed yet.
    contact_reference_adopted_ = true;
    mpc_ready_.store(wolf_controller::mpc_contract::allowMpcStart(
      active, true, true, contacts_fresh,
      mpc_observation_pub_ && controller_->getIDProblem()->externalMpcReferencesReady(contact_reference_timeout_)),
      std::memory_order_release);
  } else if (!external) {
    contact_reference_adopted_ = false;
    controller_->getIDProblem()->clearPlannedContactStates();
  }
}

void ControllerRosWrapper::updateCoupledReference()
{
  auto* problem = controller_->getIDProblem();
  const bool active = controller_->getStateMachine()->getCurrentState() == wolf_controller::StateMachine::ACTIVE;
  const auto* sample = coupled_observation_pub_ ? coupled_policy_.readFromRT() : nullptr;
  if (active && sample && sample->valid &&
      sample->epoch == coupled_epoch_.load(std::memory_order_acquire)) {
    const auto age = std::chrono::duration<double>(std::chrono::steady_clock::now() - sample->received).count();
    if (age >= 0.0 && age <= contact_reference_timeout_ && problem->setCoupledReference(sample->reference)) {
      mpc_ready_.store(true, std::memory_order_release);
      return;
    }
  }
  problem->clearCoupledReference();
  if (active && controller_->getControlMode() == wolf_controller::ControllerCore::EXT)
    applyEmergencyStop();
  else if (active && controller_->getRequestedControlMode() == wolf_controller::ControllerCore::EXT)
    controller_->selectControlMode("WPG");
}

void ControllerRosWrapper::publish(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  const auto state = controller_->getStateMachine()->getCurrentState();
  const auto previous = observed_state_.exchange(state, std::memory_order_acq_rel);
  if (state == wolf_controller::StateMachine::ANOMALY && state != previous) {
    // Keep an asynchronous transition waiter interrupted even after ANOMALY
    // returns to IDLE. Queued work from the interrupted session is stale.
    reference_generation_.fetch_add(1, std::memory_order_acq_rel);
  }
  if (coupled_mpc_ && state != previous &&
      (state == wolf_controller::StateMachine::ACTIVE || previous == wolf_controller::StateMachine::ACTIVE)) {
    coupled_epoch_.fetch_add(1, std::memory_order_acq_rel);
  }
  observed_mode_.store(controller_->getControlMode(), std::memory_order_release);
  requested_mode_.store(controller_->getRequestedControlMode(), std::memory_order_release);
  completed_operation_.store(applied_operation_, std::memory_order_release);
  completion_changed_.notify_all();

  if(controller_->getIDProblem())
    controller_->getIDProblem()->publish();


  if(controller_state_pub_.get() && controller_state_pub_->trylock())
  {
    controller_state_pub_->msg_.current_state = controller_->getStateMachine()->getStateAsString();
    controller_state_pub_->msg_.current_mode  = controller_->getModeAsString();
    controller_state_pub_->msg_.header.stamp  = time;
    controller_state_pub_->unlockAndPublish();
  }

  const std::vector<std::string>& foot_names = controller_->getRobotModel()->getFootNames();
  std::string current_foot_names;
  if(foot_holds_pub_.get() && foot_holds_pub_->trylock())
  {
    for(unsigned int i=0; i <foot_names.size(); i++)
    {
      current_foot_names = foot_names[i];
      foot_holds_pub_->msg_.name[i] = current_foot_names;
      foot_holds_pub_->msg_.desired_foothold[i].x = controller_->getFootholdsPlanner()->getDesiredFoothold(foot_names[i]).x();
      foot_holds_pub_->msg_.desired_foothold[i].y = controller_->getFootholdsPlanner()->getDesiredFoothold(foot_names[i]).y();
      foot_holds_pub_->msg_.desired_foothold[i].z = controller_->getFootholdsPlanner()->getDesiredFoothold(foot_names[i]).z();
      foot_holds_pub_->msg_.virtual_foothold[i].x = controller_->getFootholdsPlanner()->getVirtualFoothold(foot_names[i]).x();
      foot_holds_pub_->msg_.virtual_foothold[i].y = controller_->getFootholdsPlanner()->getVirtualFoothold(foot_names[i]).y();
      foot_holds_pub_->msg_.virtual_foothold[i].z = controller_->getFootholdsPlanner()->getVirtualFoothold(foot_names[i]).z();
    }
    foot_holds_pub_->msg_.header.stamp = time;
    foot_holds_pub_->unlockAndPublish();
  }

  // Note: des_contact is defined only for the feet at the moment (imagine des_contact as the planned contact state, which
  // for the feet is given by the state machine). For this reason we are using only the feet at the moment
  //const std::vector<std::string>& contact_names = controller_->getRobotModel()->getContactNames();
  //std::string current_contact_name;
  const std::vector<std::string>& contact_names = controller_->getRobotModel()->getContactNames();
  const auto& desired_contact_states = controller_->getDesiredContactStates();
  const auto& desired_contact_forces = controller_->getDesiredContactForces();
  std::string current_contact_name;
  if(contact_forces_pub_.get() && contact_forces_pub_->trylock())
  {
    for(unsigned int i=0; i <contact_names.size(); i++)
    {
      current_contact_name = contact_names[i];
      contact_forces_pub_->msg_.name[i] = current_contact_name;
      contact_forces_pub_->msg_.contact[i] = controller_->getStateEstimator()->getContacts().at(current_contact_name);
      contact_forces_pub_->msg_.des_contact[i] = i < desired_contact_states.size() && desired_contact_states[i];
      contact_forces_pub_->msg_.contact_positions[i].x = controller_->getStateEstimator()->getContactPositionInWorld().at(current_contact_name)(0);
      contact_forces_pub_->msg_.contact_positions[i].y = controller_->getStateEstimator()->getContactPositionInWorld().at(current_contact_name)(1);
      contact_forces_pub_->msg_.contact_positions[i].z = controller_->getStateEstimator()->getContactPositionInWorld().at(current_contact_name)(2);

      contact_forces_pub_->msg_.contact_forces[i].force.x = controller_->getStateEstimator()->getContactForces().at(current_contact_name)(0);
      contact_forces_pub_->msg_.contact_forces[i].force.y = controller_->getStateEstimator()->getContactForces().at(current_contact_name)(1);
      contact_forces_pub_->msg_.contact_forces[i].force.z = controller_->getStateEstimator()->getContactForces().at(current_contact_name)(2);

      contact_forces_pub_->msg_.des_contact_forces[i].force.x = i < desired_contact_forces.size() ? desired_contact_forces[i](0) : 0.0;
      contact_forces_pub_->msg_.des_contact_forces[i].force.y = i < desired_contact_forces.size() ? desired_contact_forces[i](1) : 0.0;
      contact_forces_pub_->msg_.des_contact_forces[i].force.z = i < desired_contact_forces.size() ? desired_contact_forces[i](2) : 0.0;
    }
    contact_forces_pub_->msg_.header.stamp = time;
    contact_forces_pub_->unlockAndPublish();
  }

  if (support_selection_pub_ && support_selection_pub_->trylock()) {
    const auto* problem = controller_->getIDProblem();
    const bool solving = problem && controller_->appliedInverseDynamics();
    for (auto& entry : support_selection_pub_->msg_.status.front().values) {
      entry.value.front() = solving && problem->isContactEnabled(entry.key) ? '1' : '0';
    }
    support_selection_pub_->msg_.header.stamp = time;
    support_selection_pub_->unlockAndPublish();
  }

  if (support_waist_reference_pub_ && support_waist_reference_pub_->trylock()) {
    Eigen::Affine3d reference;
    controller_->getIDProblem()->getWaistTask()->getReference(reference);
    auto& message = support_waist_reference_pub_->msg_;
    message.header.stamp = time;
    message.pose.position.x = reference.translation().x();
    message.pose.position.y = reference.translation().y();
    message.pose.position.z = reference.translation().z();
    const Eigen::Quaterniond rotation(reference.linear());
    message.pose.orientation.x = rotation.x();
    message.pose.orientation.y = rotation.y();
    message.pose.orientation.z = rotation.z();
    message.pose.orientation.w = rotation.w();
    support_waist_reference_pub_->unlockAndPublish();
  }

  if (support_arm_effort_pub_ && support_arm_effort_pub_->trylock()) {
    auto& message = support_arm_effort_pub_->msg_;
    const auto& efforts = controller_->getDesiredJointEfforts();
    for (std::size_t index = 0; index < support_arm_effort_indices_.size(); ++index) {
      message.effort[index] = efforts(support_arm_effort_indices_[index]);
    }
    message.header.stamp = time;
    support_arm_effort_pub_->unlockAndPublish();
  }

  if(terrain_estimation_pub_.get() && terrain_estimation_pub_->trylock())
  {
    for(unsigned int i=0; i <foot_names.size(); i++)
    {
      terrain_estimation_pub_->msg_.central_point.x = controller_->getTerrainEstimator()->getTerrainPositionWorld().x();
      terrain_estimation_pub_->msg_.central_point.y = controller_->getTerrainEstimator()->getTerrainPositionWorld().y();
      terrain_estimation_pub_->msg_.central_point.z = controller_->getTerrainEstimator()->getTerrainPositionWorld().z();

      terrain_estimation_pub_->msg_.terrain_normal.x = controller_->getTerrainEstimator()->getTerrainNormal().x();
      terrain_estimation_pub_->msg_.terrain_normal.y = controller_->getTerrainEstimator()->getTerrainNormal().y();
      terrain_estimation_pub_->msg_.terrain_normal.z = controller_->getTerrainEstimator()->getTerrainNormal().z();
    }
    terrain_estimation_pub_->msg_.header.stamp = time;
    terrain_estimation_pub_->unlockAndPublish();
  }

  if(friction_cones_pub_.get() && friction_cones_pub_->trylock())
  {
    for(unsigned int i=0; i <foot_names.size(); i++)
    {
      friction_cones_pub_->msg_.foot_positions[i].x = controller_->getRobotModel()->getFeetPositionInBase().at(foot_names[i]).x();
      friction_cones_pub_->msg_.foot_positions[i].y = controller_->getRobotModel()->getFeetPositionInBase().at(foot_names[i]).y();
      friction_cones_pub_->msg_.foot_positions[i].z = controller_->getRobotModel()->getFeetPositionInBase().at(foot_names[i]).z();

      friction_cones_pub_->msg_.cone_axis[i].x = controller_->getTerrainEstimator()->getTerrainNormal().x();
      friction_cones_pub_->msg_.cone_axis[i].y = controller_->getTerrainEstimator()->getTerrainNormal().y();
      friction_cones_pub_->msg_.cone_axis[i].z = controller_->getTerrainEstimator()->getTerrainNormal().z();

      friction_cones_pub_->msg_.mus[i].data = (controller_->getIDProblem() ? controller_->getIDProblem()->getFrictionConesMu() : 1.0);
    }
    friction_cones_pub_->msg_.header.stamp = time;
    friction_cones_pub_->unlockAndPublish();
  }

  if(capture_point_pub_.get() && capture_point_pub_->trylock())
  {
    const std::vector<std::string>& ordered_foot_names = controller_->getFootholdsPlanner()->getPushRecovery()->getOrderedFootNames();

    for(unsigned int i=0; i <N_LEGS; i++)
    {
      capture_point_pub_->msg_.support_polygon.points[i].x = controller_->getFootholdsPlanner()->getPushRecovery()->getSupportPolygonEdges()[i].x();
      capture_point_pub_->msg_.support_polygon.points[i].y = controller_->getFootholdsPlanner()->getPushRecovery()->getSupportPolygonEdges()[i].y();
      capture_point_pub_->msg_.support_polygon.points[i].z = controller_->getRobotModel()->getFootPositionInWorld(ordered_foot_names[i]).z();
    }
    capture_point_pub_->msg_.com.x = controller_->getFootholdsPlanner()->getPushRecovery()->getComPositionXY().x();
    capture_point_pub_->msg_.com.y = controller_->getFootholdsPlanner()->getPushRecovery()->getComPositionXY().y();
    capture_point_pub_->msg_.com.z = controller_->getTerrainEstimator()->getTerrainPositionWorld().z();
    capture_point_pub_->msg_.capture_point.x = controller_->getFootholdsPlanner()->getPushRecovery()->getCapturePoint().x();
    capture_point_pub_->msg_.capture_point.y = controller_->getFootholdsPlanner()->getPushRecovery()->getCapturePoint().y();
    capture_point_pub_->msg_.capture_point.z = controller_->getTerrainEstimator()->getTerrainPositionWorld().z();
    capture_point_pub_->msg_.header.stamp = time;
    capture_point_pub_->unlockAndPublish();
  }

  // Advance model time even when the realtime publisher is busy. Otherwise
  // dropped publications make the MPC clock run slower than the controller.
  if (std::isfinite(period.seconds()) && period.seconds() >= 0.0)
    mpc_time_ += period.seconds();
  else
    mpc_time_ = 0.0;

  const auto fillObservation = [&](wolf_msgs::msg::MpcObservation& message) {
    using namespace wolf_controller::mpc_contract;
    controller_->getRobotModel()->getCentroidalMomentum(tmp_vector6d_);
    controller_->getRobotModel()->getFloatingBasePose(tmp_affine3d_);
    const double mass = controller_->getRobotModel()->getMass();
    for (std::size_t i = 0; i < 6; ++i)
      message.state.value[i] = tmp_vector6d_(i) / mass;
    for (std::size_t i = 0; i < 3; ++i)
      message.state.value[6 + i] = tmp_affine3d_.translation()(i);

    base_rpy_ = wolf_controller_utils::rotToRpy(tmp_affine3d_.linear());
    wolf_controller_utils::unwrap(base_rpy_prev_, base_rpy_);
    message.state.value[9] = base_rpy_.z();
    message.state.value[10] = base_rpy_.y();
    message.state.value[11] = base_rpy_.x();
    base_rpy_prev_ = base_rpy_;
    controller_->getRobotModel()->getJointPosition(tmp_vectorXd_);
    for (std::size_t i = 0; i < mpc_joint_indices_.size(); ++i)
      message.state.value[12 + i] = tmp_vectorXd_(mpc_joint_indices_[i]);

    std::array<bool, kContactCount> contacts{};
    for (std::size_t i = 0; i < kContactCount; ++i) {
      const auto& force = controller_->getStateEstimator()->getContactForce(mpc_contact_names_[i]);
      for (std::size_t axis = 0; axis < 3; ++axis)
        message.input.value[3 * i + axis] = force(axis);
      contacts[i] = controller_->getStateEstimator()->getContact(mpc_contact_names_[i]);
    }
    controller_->getRobotModel()->getJointVelocity(tmp_vectorXd_);
    for (std::size_t i = 0; i < mpc_joint_indices_.size(); ++i)
      message.input.value[kForceCount + i] = tmp_vectorXd_(mpc_joint_indices_[i]);
    message.time = mpc_time_;
    message.mode = encodeMode(contacts);
  };
  if (mpc_observation_pub_ && mpc_observation_pub_->trylock()) {
    fillObservation(mpc_observation_pub_->msg_);
    mpc_observation_pub_->unlockAndPublish();
  }
  // Once ACTIVE ends, the state stream announces the transition. Publishing
  // a successor epoch here would look like a mid-session change if DDS
  // delivered the observation before the new controller state.
  if (state == wolf_controller::StateMachine::ACTIVE && coupled_observation_pub_ && coupled_observation_pub_->trylock()) {
    auto& message = coupled_observation_pub_->msg_;
    message.header.stamp = time;
    message.epoch = coupled_epoch_.load(std::memory_order_acquire);
    fillObservation(message.observation);
    coupled_observation_pub_->unlockAndPublish();
  }

}
