/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef DEVICES_ROS_H
#define DEVICES_ROS_H

#include <cassert>
#include <rclcpp/rclcpp.hpp>
#include <wolf_controller/devices/interface.h>
#include <wolf_controller_core/common.h>
#include <wolf_controller_core/controller_core.h>
#include <realtime_tools/realtime_buffer.h>
#include <chrono>
#include <cstdint>
#include <atomic>

template <typename msg_t>
class DeviceHandlerRosInterface : public DeviceHandlerInterface
{

public:

  DeviceHandlerRosInterface(rclcpp_lifecycle::LifecycleNode::SharedPtr node, wolf_controller::ControllerCore* controller_ptr, const std::string& topic)
    : DeviceHandlerInterface(), controller_ptr_(controller_ptr)
  {
    assert(controller_ptr);

    // The executor owns only the inbox. A taken callback may outlive this
    // handler during cleanup without touching its model or freed storage.
    cmd_sub_ = node->create_subscription<msg_t>(
          topic, 1,
          [inbox = inbox_](const typename std::shared_ptr<msg_t> msg) {
      PendingMessage pending;
      pending.message = msg;
      pending.received = std::chrono::steady_clock::now();
      pending.generation = inbox->received_generation.fetch_add(1, std::memory_order_relaxed) + 1;
      inbox->pending_message.writeFromNonRT(pending);
    });
  }

  virtual ~DeviceHandlerRosInterface() {}

  virtual void cmdCallback(const std::shared_ptr<msg_t> msg) = 0;

  void pollInput() override
  {
    const auto* pending = inbox_->pending_message.readFromRT();
    if (!pending->message) return;
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - pending->received).count();
    if (age >= timeout()) {
      deactivate();
      reset();
      return;
    }
    if (pending->generation == adopted_generation_) return;
    adopted_generation_ = pending->generation;
    // Callbacks only transfer immutable messages. Model mutations and input
    // decoding run on the controller thread, avoiding callback/update races.
    cmdCallback(pending->message);
  }

  void resetInput() override
  {
    reset();
    adopted_generation_ = inbox_->pending_message.readFromRT()->generation;
  }

protected:

  void update() // This works as a kind of state machine
  {
    // Clamp the scale values between -1 and 1
    base_velocity_x_scale_ = std::clamp(base_velocity_x_scale_, -1.0, 1.0);
    base_velocity_y_scale_ = std::clamp(base_velocity_y_scale_, -1.0, 1.0);
    base_velocity_z_scale_ = std::clamp(base_velocity_z_scale_, -1.0, 1.0);
    base_velocity_roll_scale_ = std::clamp(base_velocity_roll_scale_, -1.0, 1.0);
    base_velocity_pitch_scale_ = std::clamp(base_velocity_pitch_scale_, -1.0, 1.0);
    base_velocity_yaw_scale_ = std::clamp(base_velocity_yaw_scale_, -1.0, 1.0);

    unsigned int current_control_mode = controller_ptr_->getControlMode();
    unsigned int current_robot_state = controller_ptr_->getStateMachine()->getCurrentState();

    if (current_robot_state == wolf_controller::StateMachine::ACTIVE)
    {
      if (start_swing_ && current_control_mode == wolf_controller::ControllerCore::WPG)
      {
        controller_ptr_->getFootholdsPlanner()->setCmd(wolf_controller::FootholdsPlanner::LINEAR_AND_ANGULAR); // Start the swing
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleX(base_velocity_x_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleY(base_velocity_y_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleZ(base_velocity_z_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleRoll(base_velocity_roll_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScalePitch(base_velocity_pitch_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleYaw(base_velocity_yaw_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseLinearVelocityCmd(base_velocity_x_cmd_, base_velocity_y_cmd_, base_velocity_z_cmd_);
        controller_ptr_->getFootholdsPlanner()->setBaseAngularVelocityCmd(base_velocity_roll_cmd_, base_velocity_pitch_cmd_, base_velocity_yaw_cmd_);
      }
      else if (std::abs(base_velocity_z_scale_) > 0 ||
               std::abs(base_velocity_yaw_scale_) > 0 ||
               std::abs(base_velocity_pitch_scale_) > 0 ||
               std::abs(base_velocity_roll_scale_) > 0)
      {
        controller_ptr_->getFootholdsPlanner()->setCmd(wolf_controller::FootholdsPlanner::BASE_ONLY); // Move the base orientation and Z
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleX(0.0);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleY(0.0);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleZ(base_velocity_z_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleYaw(base_velocity_yaw_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScalePitch(base_velocity_pitch_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseVelocityScaleRoll(base_velocity_roll_scale_);
        controller_ptr_->getFootholdsPlanner()->setBaseLinearVelocityCmd(0.0, 0.0, base_velocity_z_cmd_);
        controller_ptr_->getFootholdsPlanner()->setBaseAngularVelocityCmd(base_velocity_roll_cmd_, base_velocity_pitch_cmd_, base_velocity_yaw_cmd_);
      }
      else
      {
        controller_ptr_->getFootholdsPlanner()->setCmd(wolf_controller::FootholdsPlanner::HOLD); // HODOR!
      }
    }
  }

  wolf_controller::ControllerCore* controller_ptr_;
  /** @brief ROS2 subscription for the device */
  std::shared_ptr<rclcpp::Subscription<msg_t>> cmd_sub_;

private:
  struct PendingMessage {
    std::shared_ptr<msg_t> message;
    std::chrono::steady_clock::time_point received{};
    std::uint64_t generation{0};
  };
  struct Inbox {
    realtime_tools::RealtimeBuffer<PendingMessage> pending_message;
    std::atomic<std::uint64_t> received_generation{0};
  };
  std::shared_ptr<Inbox> inbox_{std::make_shared<Inbox>()};
  std::uint64_t adopted_generation_{0};

};

#endif
