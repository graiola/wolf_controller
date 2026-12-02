/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef DEVICES_INTERFACE_H
#define DEVICES_INTERFACE_H

// WoLF
#include <wolf_controller_core/common.h>

// WoLF
#include <wolf_controller_utils/mux.h>

// STD
#include <memory>
#include <algorithm>
#include <array>
#include <cmath>

class DeviceHandlerInterface : public wolf_controller_utils::Input
{

public:

    /**
     * @brief Shared pointer to DeviceHandlerInterface
     */
    typedef std::shared_ptr<DeviceHandlerInterface> Ptr;

    /**
     * @brief Shared pointer to const DeviceHandlerInterface
     */
    typedef std::shared_ptr<const DeviceHandlerInterface> ConstPtr;

    DeviceHandlerInterface()
    {
      reset();
    }

    void reset()
    {
      base_velocity_x_scale_     = 0.0;
      base_velocity_y_scale_     = 0.0;
      base_velocity_z_scale_     = 0.0;
      base_velocity_yaw_scale_   = 0.0;
      base_velocity_pitch_scale_ = 0.0;
      base_velocity_roll_scale_  = 0.0;
      base_velocity_x_cmd_       = 0.0;
      base_velocity_y_cmd_       = 0.0;
      base_velocity_z_cmd_       = 0.0;
      base_velocity_yaw_cmd_     = 0.0;
      base_velocity_pitch_cmd_   = 0.0;
      base_velocity_roll_cmd_    = 0.0;
      start_swing_               = false;
    }

    virtual ~DeviceHandlerInterface() {}

    std::array<double, 6> command() const
    {
      const std::array<double, 6> values{
        base_velocity_x_cmd_ * base_velocity_x_scale_,
        base_velocity_y_cmd_ * base_velocity_y_scale_,
        base_velocity_z_cmd_ * base_velocity_z_scale_,
        base_velocity_roll_cmd_ * base_velocity_roll_scale_,
        base_velocity_pitch_cmd_ * base_velocity_pitch_scale_,
        base_velocity_yaw_cmd_ * base_velocity_yaw_scale_};
      return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); })
        ? values : std::array<double, 6>{};
    }

    virtual void updateInput()
    {
        update();
    }

    virtual void resetInput()
    {
        reset();
    }

protected:

    virtual void update() = 0;

    double base_velocity_x_scale_;
    double base_velocity_y_scale_;
    double base_velocity_z_scale_;
    double base_velocity_yaw_scale_;
    double base_velocity_pitch_scale_;
    double base_velocity_roll_scale_;
    double base_velocity_x_cmd_;
    double base_velocity_y_cmd_;
    double base_velocity_z_cmd_;
    double base_velocity_yaw_cmd_;
    double base_velocity_pitch_cmd_;
    double base_velocity_roll_cmd_;
    bool   start_swing_;
};

class DevicesHandler
{
public:

    enum priority_t {HIGH=0,MEDIUM=1,LOW=2};

    DevicesHandler() {}

    void addDevice(priority_t priority, DeviceHandlerInterface::Ptr device)
    {
        devices_.push_back(device);
        mux_.addInput(priority,device.get());
    }

    void writeToOutput(const double& period)
    {
        auto* selected = mux_.selectInput(period);
        selected_command_ = selected
          ? static_cast<DeviceHandlerInterface*>(selected)->command() : std::array<double, 6>{};
    }

    const std::array<double, 6>& selectedCommand() const { return selected_command_; }
    void reset() { mux_.reset(); selected_command_.fill(0.0); }
    void clear() { mux_.clear(); devices_.clear(); selected_command_.fill(0.0); }

private:
    std::vector<DeviceHandlerInterface::Ptr> devices_;
    wolf_controller_utils::Mux mux_;
    std::array<double, 6> selected_command_{};
};



#endif
