/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef CONTROLLER_WRAPPER_H
#define CONTROLLER_WRAPPER_H

// ROS
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_publisher.h>
#include <realtime_tools/realtime_buffer.h>
#include <std_srvs/srv/trigger.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

// Eigen
#include <Eigen/Core>
#include <Eigen/Dense>
#include <wolf_controller_core/common.h>

// Generated
#include <wolf_msgs/msg/contact_forces.hpp>
#include <wolf_msgs/msg/foot_holds.hpp>
#include <wolf_msgs/msg/terrain_estimation.hpp>
#include <wolf_msgs/msg/friction_cones.hpp>
#include <wolf_msgs/msg/capture_point.hpp>
#include <wolf_msgs/msg/controller_state.hpp>
#include <wolf_msgs/msg/mpc_observation.hpp>
#include <wolf_msgs/msg/loco_manipulation_observation.hpp>
#include <wolf_msgs/msg/loco_manipulation_policy.hpp>
#include <wolf_msgs/srv/float32.hpp>
#include <wolf_msgs/srv/string.hpp>

// WoLF
#include <wolf_controller_core/controller_core.h>
#include <wolf_controller/mpc_contract.h>
#include <wolf_controller_utils/bounded_command_queue.h>
#include <wolf_controller_utils/callback_gate.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
class ControllerRosWrapper
{

public:

    const std::string CLASS_NAME = "ControllerRosWrapper";

    using Ptr = std::shared_ptr<ControllerRosWrapper>;

    ControllerRosWrapper(rclcpp_lifecycle::LifecycleNode::SharedPtr controller_node, wolf_controller::ControllerCore* const controller_ptr);
    ~ControllerRosWrapper();

    using TriggerRequest = std_srvs::srv::Trigger::Request;
    using TriggerResponse = std_srvs::srv::Trigger::Response;
    using Float32Request = wolf_msgs::srv::Float32::Request;
    using Float32Response = wolf_msgs::srv::Float32::Response;
    using StringRequest = wolf_msgs::srv::String::Request;
    using StringResponse = wolf_msgs::srv::String::Response;

    bool increaseSwingFrequencyCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool decreaseSwingFrequencyCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool setSwingFrequencyCB(const Float32Request::SharedPtr req, Float32Response::SharedPtr res);

    bool setDutyFactorCB(const Float32Request::SharedPtr req, Float32Response::SharedPtr res);

    bool activatePushRecoveryCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool activateStepReflexCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool setStepHeightCB(const Float32Request::SharedPtr req, Float32Response::SharedPtr res);

    bool increaseStepHeightCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool decreaseStepHeightCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool switchControlModeCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool setControlModeCB(const StringRequest::SharedPtr req, StringResponse::SharedPtr res);

    bool switchGaitCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool switchPostureCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool emergencyStopCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool resetBaseCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool standUpCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    bool standDownCB(const TriggerRequest::SharedPtr req, TriggerResponse::SharedPtr res);

    void publish(const rclcpp::Time& time, const rclcpp::Duration& period);

    // Called on the controller thread before ControllerCore::update().
    void updateExternalReferences();
    void setActive(bool active);
    void publishSelectedTwist(const std::array<double, 6>& command);

protected:

    /** @brief Real time publisher - controller state */
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::ControllerState>> controller_state_pub_;
    /** @brief Real time publisher - contact forces */
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::ContactForces>> contact_forces_pub_;
    /** @brief Real time publisher - foot holds */
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::FootHolds>> foot_holds_pub_;
    /** @brief Real time publisher - terrain estimation */
    std::shared_ptr<realtime_tools::RealtimePublisher<diagnostic_msgs::msg::DiagnosticArray>> support_selection_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>> support_waist_reference_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> support_arm_effort_pub_;
    std::vector<unsigned int> support_arm_effort_indices_;
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::TerrainEstimation>> terrain_estimation_pub_;
    /** @brief Real time publisher - friction cones */
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::FrictionCones>> friction_cones_pub_;
    /** @brief Real time publisher - capture point */
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::CapturePoint>> capture_point_pub_;
    /** @brief Real time publisher - MPC observation */
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::MpcObservation>> mpc_observation_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<wolf_msgs::msg::LocoManipulationObservation>> coupled_observation_pub_;
    rclcpp::Subscription<wolf_msgs::msg::LocoManipulationPolicy>::SharedPtr coupled_policy_sub_;
    struct CoupledPolicySample {
      wolf_wbid::IDProblem::CoupledReference reference;
      std::chrono::steady_clock::time_point received{};
      std::uint64_t epoch{0};
      bool valid{false};
    };
    realtime_tools::RealtimeBuffer<CoupledPolicySample> coupled_policy_;
    std::atomic<std::uint64_t> coupled_epoch_{1};
    std::uint64_t last_coupled_policy_epoch_{0};
    std::uint64_t last_coupled_policy_sequence_{0};
    bool coupled_mpc_{false};
    void updateCoupledReference();

    struct ContactReference {
      std::array<bool, wolf_controller::mpc_contract::kContactCount> states{};
      std::chrono::steady_clock::time_point received{};
      bool valid{false};
      std::uint64_t generation{0};
    };
    realtime_tools::RealtimeBuffer<ContactReference> contact_reference_;
    rclcpp::Subscription<wolf_msgs::msg::ContactForces>::SharedPtr contact_reference_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr mpc_parameters_callback_;
    double contact_reference_timeout_{0.25};
    std::atomic<bool> contact_reference_adopted_{false};
    bool contact_watchdog_stopped_{false};
    std::vector<std::string> mpc_contact_names_;
    std::vector<std::size_t> mpc_joint_indices_;
    double mpc_time_{0.0};
    std::atomic<std::uint64_t> reference_generation_{1};
    std::atomic<bool> active_{false};
    std::atomic<bool> mpc_ready_{false};
    std::atomic<unsigned int> requested_mode_{wolf_controller::ControllerCore::WPG};
    std::atomic<std::int64_t> last_cycle_ns_{0};
    std::atomic<bool> emergency_stop_requested_{false};
    std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::Twist>> selected_twist_pub_;

    enum class CommandType {
      IncreaseSwing, DecreaseSwing, SetSwing, SetDuty, PushRecovery, StepReflex,
      SetHeight, IncreaseHeight, DecreaseHeight, Wpg, Mpc, ResetBase,
      SwitchGait, SwitchPosture, StandUp, StandDown
    };
    struct Command {
      CommandType type;
      double value{0.0};
      std::uint64_t operation{0};
      std::int64_t deadline_ns{0};
      std::uint64_t generation{0};
    };
    wolf_controller_utils::BoundedCommandQueue<Command> commands_;
    bool enqueue(CommandType type, double value = 0.0);
    bool mpcReady() const;
    void applyCommands();
    void applyEmergencyStop();
    bool completeOperation(CommandType type, TriggerResponse::SharedPtr response);
    void initialize(const rclcpp_lifecycle::LifecycleNode::SharedPtr& controller_node);
    std::shared_ptr<wolf_controller_utils::CallbackGate> callback_gate_{
      std::make_shared<wolf_controller_utils::CallbackGate>()};
    template <typename Request, typename Response>
    auto guardedCallback(bool (ControllerRosWrapper::*callback)(std::shared_ptr<Request>, std::shared_ptr<Response>))
    {
      return [this, gate = callback_gate_, callback](std::shared_ptr<Request> request, std::shared_ptr<Response> response) {
        auto lease = gate->enter();
        if (!lease) { response->success = false; return; }
        (this->*callback)(std::move(request), std::move(response));
      };
    }
    rclcpp::CallbackGroup::SharedPtr services_callback_group_;
    std::mutex operation_mutex_;
    std::mutex completion_mutex_;
    std::condition_variable completion_changed_;
    double service_completion_timeout_{60.0};
    std::uint64_t operation_sequence_{0};
    std::uint64_t applied_operation_{0};
    std::atomic<std::uint64_t> completed_operation_{0};
    std::atomic<unsigned int> observed_state_{wolf_controller::StateMachine::IDLE};
    std::atomic<unsigned int> observed_mode_{wolf_controller::ControllerCore::WPG};
    /** @brief Controller pnt */
    wolf_controller::ControllerCore* controller_;
    /** @brief ROS services */
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_control_mode_;
    rclcpp::Service<wolf_msgs::srv::String>::SharedPtr set_control_mode_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_gait_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_posture_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stand_up_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stand_down_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr emergency_stop_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_base_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr increase_step_height_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr decrease_step_height_;
    rclcpp::Service<wolf_msgs::srv::Float32>::SharedPtr set_step_height_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activate_push_recovery_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activate_step_reflex_;
    rclcpp::Service<wolf_msgs::srv::Float32>::SharedPtr set_swing_frequency_;
    rclcpp::Service<wolf_msgs::srv::Float32>::SharedPtr set_duty_factor_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr increase_swing_frequency_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr decrease_swing_frequency_;

    /** @brief tmp variables */
    Eigen::Vector6d tmp_vector6d_;
    Eigen::Affine3d tmp_affine3d_;
    Eigen::Vector3d tmp_vector3d_;
    Eigen::VectorXd tmp_vectorXd_;

    /** @brief angles variables */
    Eigen::Vector3d base_rpy_;
    Eigen::Vector3d base_rpy_prev_;

};

#endif // CONTROLLER_WRAPPER_H
