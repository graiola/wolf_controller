/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef CONTROLLER_PLUGIN_H
#define CONTROLLER_PLUGIN_H

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <nav_msgs/msg/odometry.hpp>

// ROS2 control
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

// WoLF
#include <wolf_controller_core/controller_core.h>
#include <wolf_controller/devices/interface.h>
#include <wolf_controller/controller_wrapper.h>
#include <wolf_controller_utils/tools.h>
#include <wolf_controller_utils/ros2_param_getter.h>

// Eigen
#include <Eigen/Geometry>

// STD
#include <atomic>
#include <thread>
#include <chrono>
#include <memory>
#include <vector>
#include <mutex>
#include <condition_variable>

namespace wolf_controller
{

class WolfController : public
    controller_interface::ControllerInterface
{
public:

  const std::string CLASS_NAME = "WolfController";

  /**
     * @brief Shared pointer to WolfController
     */
  typedef std::shared_ptr<WolfController> Ptr;

  /**
     * @brief Weak pointer to WolfController
     */
  typedef std::weak_ptr<WolfController> WeakPtr;

  /**
     * @brief Shared pointer to const WolfController
     */
  typedef std::shared_ptr<const WolfController> ConstPtr;

  /** @brief Constructor function */
  WolfController();

  /** @brief Destructor function */
  ~WolfController() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  CallbackReturn on_init() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:

  struct JointHandle
  {
    // References to state interfaces (position, velocity, effort)
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> position_state_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> velocity_state_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> effort_state_;

    // Reference to command interface (effort command)
    std::reference_wrapper<hardware_interface::LoanedCommandInterface> effort_command_;

    std::string name_;

    // Constructor to initialize the struct
    JointHandle(
        const hardware_interface::LoanedStateInterface &position,
        const hardware_interface::LoanedStateInterface &velocity,
        const hardware_interface::LoanedStateInterface &effort_state,
        hardware_interface::LoanedCommandInterface &effort_command,
        const std::string& name)
        : position_state_(position),
          velocity_state_(velocity),
          effort_state_(effort_state),
          effort_command_(effort_command),
          name_(name)
    {}
  };

  struct IMUHandle
  {
    // References to IMU state interfaces (orientation, angular velocity, linear acceleration)
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> orientation_x_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> orientation_y_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> orientation_z_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> orientation_w_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> angular_velocity_x_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> angular_velocity_y_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> angular_velocity_z_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> linear_acceleration_x_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> linear_acceleration_y_;
    std::reference_wrapper<const hardware_interface::LoanedStateInterface> linear_acceleration_z_;

    std::string name_;

    // Constructor to initialize the struct
    IMUHandle(
      const hardware_interface::LoanedStateInterface &orientation_x,
      const hardware_interface::LoanedStateInterface &orientation_y,
      const hardware_interface::LoanedStateInterface &orientation_z,
      const hardware_interface::LoanedStateInterface &orientation_w,
      const hardware_interface::LoanedStateInterface &angular_velocity_x,
      const hardware_interface::LoanedStateInterface &angular_velocity_y,
      const hardware_interface::LoanedStateInterface &angular_velocity_z,
      const hardware_interface::LoanedStateInterface &linear_acceleration_x,
      const hardware_interface::LoanedStateInterface &linear_acceleration_y,
      const hardware_interface::LoanedStateInterface &linear_acceleration_z,
      const std::string& name)
      : orientation_x_(orientation_x),
        orientation_y_(orientation_y),
        orientation_z_(orientation_z),
        orientation_w_(orientation_w),
        angular_velocity_x_(angular_velocity_x),
        angular_velocity_y_(angular_velocity_y),
        angular_velocity_z_(angular_velocity_z),
        linear_acceleration_x_(linear_acceleration_x),
        linear_acceleration_y_(linear_acceleration_y),
        linear_acceleration_z_(linear_acceleration_z),
        name_(name)
    {}
  };

  std::vector<JointHandle> joint_handles_;

  std::unique_ptr<IMUHandle> imu_handle_;

  std::string robot_name_;
  std::string tf_prefix_;
  std::string imu_name_;
  std::string odom_topic_;
  std::string base_link_frame_;
  std::vector<std::string> joint_names_;
  double period_{0.001};
  double max_update_period_{0.1};
  rclcpp::Time prev_time_{0, 0, RCL_ROS_TIME};
  bool have_previous_time_{false};
  unsigned int zero_period_cycles_{0};  ///< Consecutive updates with no elapsed time.
  bool use_effort_command_for_estimation_{false};
  bool publish_odom_tf_{true};
  bool publish_odom_msg_{true};
  double odom_pub_rate_{250.0};
  bool configured_{false};
  bool active_{false};

  DevicesHandler devices_;
  ControllerRosWrapper::Ptr ros_wrapper_;
  ControllerCore::Ptr controller_;
  std::unique_ptr<wolf_controller_utils::ScopedLocalControllerParamNode> scoped_param_node_;
  Eigen::Quaterniond tmp_quat_{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d tmp_gyro_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tmp_acc_{Eigen::Vector3d::Zero()};

  // The publisher owns no model pointers. The update thread copies a fixed-size
  // snapshot with try_lock; publishing never blocks the controller cycle.
  struct OdometrySnapshot {
    Eigen::Affine3d world_T_base{Eigen::Affine3d::Identity()};
    Eigen::Affine3d odom_T_base{Eigen::Affine3d::Identity()};
    Eigen::Matrix3d base_rotation_hf{Eigen::Matrix3d::Identity()};
    Eigen::Vector6d twist{Eigen::Vector6d::Zero()};
    double height{0.0};
    double yaw{0.0};
    std::int64_t stamp{0};
    std::uint64_t sequence{0};
  };
  OdometrySnapshot odometry_snapshot_;
  std::mutex odometry_mutex_;
  std::mutex publisher_wait_mutex_;
  std::condition_variable publisher_wakeup_;
  std::atomic<bool> stopping_{true};
  std::atomic<bool> publisher_failed_{false};
  std::thread odom_publisher_thread_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  void stopPublisher();
  void clearRuntime();
  void declareCartesianGains(const std::string& task);
  void zeroEffortCommands();
  void captureOdometry(const rclcpp::Time& time);
  void odomPublisher();
  bool readJoints();
  bool readImu();

};

} // namespace wolf_controller

#endif
