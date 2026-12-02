/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef DEVICES_KEYBOARD_H
#define DEVICES_KEYBOARD_H

#include <geometry_msgs/msg/twist.hpp>
#include <wolf_controller/devices/ros.h>

class KeyboardHandler : public DeviceHandlerRosInterface<geometry_msgs::msg::Twist>
{

public:

    /**
     * @brief Shared pointer to KeyboardHandler
     */
    typedef std::shared_ptr<KeyboardHandler> Ptr;

    /**
     * @brief Shared pointer to const KeyboardHandler
     */
    typedef std::shared_ptr<const KeyboardHandler> ConstPtr;

    KeyboardHandler(rclcpp_lifecycle::LifecycleNode::SharedPtr node, wolf_controller::ControllerCore* controller_ptr, const std::string& topic = "keyboard")
        : DeviceHandlerRosInterface(node, controller_ptr, topic)
    {
    }

    void cmdCallback(const std::shared_ptr<geometry_msgs::msg::Twist> msg)
    {
        if (!msg || !std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
            !std::isfinite(msg->linear.z) || !std::isfinite(msg->angular.x) ||
            !std::isfinite(msg->angular.y) || !std::isfinite(msg->angular.z)) {
            reset();
            activate();
            return;
        }
        base_velocity_x_scale_     = static_cast<double>(msg->linear.x);
        base_velocity_y_scale_     = static_cast<double>(msg->linear.y);
        base_velocity_z_scale_     = static_cast<double>(msg->linear.z);
        base_velocity_roll_scale_  = static_cast<double>(msg->angular.x);
        base_velocity_pitch_scale_ = static_cast<double>(msg->angular.y);
        base_velocity_yaw_scale_   = static_cast<double>(msg->angular.z);

        base_velocity_x_cmd_       = controller_ptr_->getBaseLinearVelocityCmdX();
        base_velocity_y_cmd_       = controller_ptr_->getBaseLinearVelocityCmdY();
        base_velocity_z_cmd_       = controller_ptr_->getBaseLinearVelocityCmdZ();
        base_velocity_roll_cmd_    = controller_ptr_->getBaseAngularVelocityCmdRoll();
        base_velocity_pitch_cmd_   = controller_ptr_->getBaseAngularVelocityCmdPitch();
        base_velocity_yaw_cmd_     = controller_ptr_->getBaseAngularVelocityCmdYaw();

        if(std::abs(base_velocity_x_scale_) > 0.0 || std::abs(base_velocity_y_scale_) > 0.0 || std::abs(base_velocity_yaw_scale_) > 0.0)
            start_swing_ = true;
        else
            start_swing_ = false;

        // A zero command is an active stop lease and preempts lower priorities.
        activate();
    }
};

#endif
