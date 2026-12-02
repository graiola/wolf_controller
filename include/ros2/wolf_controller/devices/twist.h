/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef DEVICES_TWIST_H
#define DEVICES_TWIST_H

#include <geometry_msgs/msg/twist.hpp>
#include <wolf_controller/devices/ros.h>

class TwistHandler : public DeviceHandlerRosInterface<geometry_msgs::msg::Twist>
{

public:

    /**
     * @brief Shared pointer to TwistHandler
     */
    using Ptr = std::shared_ptr<TwistHandler>;

    /**
     * @brief Shared pointer to const TwistHandler
     */
    using ConstPtr = std::shared_ptr<const TwistHandler>;

    TwistHandler(rclcpp_lifecycle::LifecycleNode::SharedPtr node, wolf_controller::ControllerCore* controller_ptr, const std::string& topic = "twist")
        : DeviceHandlerRosInterface<geometry_msgs::msg::Twist>(node, controller_ptr, topic)
    {
    }

    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        if (!msg || !std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
            !std::isfinite(msg->linear.z) || !std::isfinite(msg->angular.x) ||
            !std::isfinite(msg->angular.y) || !std::isfinite(msg->angular.z)) {
            reset();
            activate();
            return;
        }
        start_swing_             = false;
        base_velocity_x_cmd_     = static_cast<double>(msg->linear.x);
        base_velocity_y_cmd_     = static_cast<double>(msg->linear.y);
        base_velocity_z_cmd_     = static_cast<double>(msg->linear.z);
        base_velocity_roll_cmd_  = static_cast<double>(msg->angular.x);
        base_velocity_pitch_cmd_ = static_cast<double>(msg->angular.y);
        base_velocity_yaw_cmd_   = static_cast<double>(msg->angular.z);

        base_velocity_x_cmd_ = std::clamp(base_velocity_x_cmd_, -std::abs(controller_ptr_->getBaseLinearVelocityCmdX()), std::abs(controller_ptr_->getBaseLinearVelocityCmdX()));
        base_velocity_y_cmd_ = std::clamp(base_velocity_y_cmd_, -std::abs(controller_ptr_->getBaseLinearVelocityCmdY()), std::abs(controller_ptr_->getBaseLinearVelocityCmdY()));
        base_velocity_z_cmd_ = std::clamp(base_velocity_z_cmd_, -std::abs(controller_ptr_->getBaseLinearVelocityCmdZ()), std::abs(controller_ptr_->getBaseLinearVelocityCmdZ()));
        base_velocity_roll_cmd_ = std::clamp(base_velocity_roll_cmd_, -std::abs(controller_ptr_->getBaseAngularVelocityCmdRoll()), std::abs(controller_ptr_->getBaseAngularVelocityCmdRoll()));
        base_velocity_pitch_cmd_ = std::clamp(base_velocity_pitch_cmd_, -std::abs(controller_ptr_->getBaseAngularVelocityCmdPitch()), std::abs(controller_ptr_->getBaseAngularVelocityCmdPitch()));
        base_velocity_yaw_cmd_ = std::clamp(base_velocity_yaw_cmd_, -std::abs(controller_ptr_->getBaseAngularVelocityCmdYaw()), std::abs(controller_ptr_->getBaseAngularVelocityCmdYaw()));
        if (std::abs(base_velocity_x_cmd_)     > 0.0) { base_velocity_x_scale_     = 1.0; start_swing_ = true; } else { base_velocity_x_scale_     = 0.0; }
        if (std::abs(base_velocity_y_cmd_)     > 0.0) { base_velocity_y_scale_     = 1.0; start_swing_ = true; } else { base_velocity_y_scale_     = 0.0; }
        if (std::abs(base_velocity_z_cmd_)     > 0.0) { base_velocity_z_scale_     = 1.0;                      } else { base_velocity_z_scale_     = 0.0; }
        if (std::abs(base_velocity_roll_cmd_)  > 0.0) { base_velocity_roll_scale_  = 1.0;                      } else { base_velocity_roll_scale_  = 0.0; }
        if (std::abs(base_velocity_pitch_cmd_) > 0.0) { base_velocity_pitch_scale_ = 1.0;                      } else { base_velocity_pitch_scale_ = 0.0; }
        if (std::abs(base_velocity_yaw_cmd_)   > 0.0) { base_velocity_yaw_scale_   = 1.0; start_swing_ = true; } else { base_velocity_yaw_scale_   = 0.0; }

        // A zero command is an active stop lease and preempts lower priorities.
        activate();
    }
};

#endif
