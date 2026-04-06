// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without modification, are permitted
// provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this list of conditions
//    and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice, this list
//    of conditions and the following disclaimer in the documentation and/or other materials
//    provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its contributors may be used
//    to endorse or promote products derived from this software without specific prior
//    written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
// IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
// FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
// WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// -*- mode:c++; fill-column: 100; -*-

#include "vesc_driver/vesc_driver.h"

#include <cassert>
#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace vesc_driver
{

using std::placeholders::_1;
using std_msgs::msg::Float64;
using vesc_msgs::msg::VescStateStamped;

VescDriver::VescDriver(const rclcpp::NodeOptions & options)
: Node("vesc_driver_node", options),
  vesc_(
    std::string(), std::bind(&VescDriver::vescPacketCallback, this, _1),
    std::bind(&VescDriver::vescErrorCallback, this, _1)),
  duty_cycle_limit_(*this, "duty_cycle", -1.0, 1.0),
  current_limit_(*this, "current"),
  brake_limit_(*this, "brake"),
  speed_limit_(*this, "speed"),
  position_limit_(*this, "position"),
  servo_limit_(*this, "servo", 0.0, 1.0),
  driver_mode_(MODE_INITIALIZING),
  fw_version_major_(-1),
  fw_version_minor_(-1)
{
  const auto port = declare_parameter<std::string>("port");

  try {
    vesc_.connect(port);
  } catch (const SerialException & e) {
    RCLCPP_FATAL(get_logger(), "Failed to connect to the VESC, %s.", e.what());
    throw std::runtime_error(e.what());
  }

  state_pub_ = create_publisher<VescStateStamped>("sensors/core", 10);
  servo_sensor_pub_ = create_publisher<Float64>("sensors/servo_position_command", 10);

  duty_cycle_sub_ = create_subscription<Float64>(
    "commands/motor/duty_cycle", 10, std::bind(&VescDriver::dutyCycleCallback, this, _1));
  current_sub_ = create_subscription<Float64>(
    "commands/motor/current", 10, std::bind(&VescDriver::currentCallback, this, _1));
  brake_sub_ = create_subscription<Float64>(
    "commands/motor/brake", 10, std::bind(&VescDriver::brakeCallback, this, _1));
  speed_sub_ = create_subscription<Float64>(
    "commands/motor/speed", 10, std::bind(&VescDriver::speedCallback, this, _1));
  position_sub_ = create_subscription<Float64>(
    "commands/motor/position", 10, std::bind(&VescDriver::positionCallback, this, _1));
  servo_sub_ = create_subscription<Float64>(
    "commands/servo/position", 10, std::bind(&VescDriver::servoCallback, this, _1));

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / 50.0), std::bind(&VescDriver::timerCallback, this));
}

void VescDriver::timerCallback()
{
  if (!vesc_.isConnected()) {
    RCLCPP_FATAL(get_logger(), "Unexpectedly disconnected from serial port.");
    timer_->cancel();
    rclcpp::shutdown();
    return;
  }

  if (driver_mode_ == MODE_INITIALIZING) {
    vesc_.requestFWVersion();
    if (fw_version_major_ >= 0 && fw_version_minor_ >= 0) {
      RCLCPP_INFO(
        get_logger(), "Connected to VESC with firmware version %d.%d", fw_version_major_,
        fw_version_minor_);
      driver_mode_ = MODE_OPERATING;
    }
  } else if (driver_mode_ == MODE_OPERATING) {
    vesc_.requestState();
  } else {
    assert(false && "unknown driver mode");
  }
}

void VescDriver::vescPacketCallback(const std::shared_ptr<VescPacket const> & packet)
{
  if (packet->name() == "Values") {
    const auto values = std::dynamic_pointer_cast<VescPacketValues const>(packet);

    VescStateStamped state_msg;
    state_msg.header.stamp = now();
    state_msg.state.voltage_input = values->v_in();
    state_msg.state.temperature_pcb = values->temp_pcb();
    state_msg.state.current_motor = values->current_motor();
    state_msg.state.current_input = values->current_in();
    state_msg.state.speed = values->rpm();
    state_msg.state.duty_cycle = values->duty_now();
    state_msg.state.charge_drawn = values->amp_hours();
    state_msg.state.charge_regen = values->amp_hours_charged();
    state_msg.state.energy_drawn = values->watt_hours();
    state_msg.state.energy_regen = values->watt_hours_charged();
    state_msg.state.displacement = values->tachometer();
    state_msg.state.distance_traveled = values->tachometer_abs();
    state_msg.state.fault_code = values->fault_code();

    state_pub_->publish(state_msg);
  } else if (packet->name() == "FWVersion") {
    const auto fw_version = std::dynamic_pointer_cast<VescPacketFWVersion const>(packet);
    fw_version_major_ = fw_version->fwMajor();
    fw_version_minor_ = fw_version->fwMinor();
  }
}

void VescDriver::vescErrorCallback(const std::string & error)
{
  RCLCPP_ERROR(get_logger(), "%s", error.c_str());
}

void VescDriver::dutyCycleCallback(const Float64::SharedPtr duty_cycle)
{
  if (driver_mode_ == MODE_OPERATING) {
    vesc_.setDutyCycle(duty_cycle_limit_.clip(duty_cycle->data));
  }
}

void VescDriver::currentCallback(const Float64::SharedPtr current)
{
  if (driver_mode_ == MODE_OPERATING) {
    vesc_.setCurrent(current_limit_.clip(current->data));
  }
}

void VescDriver::brakeCallback(const Float64::SharedPtr brake)
{
  if (driver_mode_ == MODE_OPERATING) {
    vesc_.setBrake(brake_limit_.clip(brake->data));
  }
}

void VescDriver::speedCallback(const Float64::SharedPtr speed)
{
  if (driver_mode_ == MODE_OPERATING) {
    vesc_.setSpeed(speed_limit_.clip(speed->data));
  }
}

void VescDriver::positionCallback(const Float64::SharedPtr position)
{
  if (driver_mode_ == MODE_OPERATING) {
    const double position_deg = position_limit_.clip(position->data) * 180.0 / M_PI;
    vesc_.setPosition(position_deg);
  }
}

void VescDriver::servoCallback(const Float64::SharedPtr servo)
{
  if (driver_mode_ == MODE_OPERATING) {
    const double servo_clipped = servo_limit_.clip(servo->data);
    vesc_.setServo(servo_clipped);

    Float64 servo_sensor_msg;
    servo_sensor_msg.data = servo_clipped;
    servo_sensor_pub_->publish(servo_sensor_msg);
  }
}

VescDriver::CommandLimit::CommandLimit(
  VescDriver & node_in, const std::string & str, double min_lower, double max_upper)
: node(node_in), name(str), lower(0.0), upper(0.0), has_lower(false), has_upper(false)
{
  const double param_min =
    node.declare_parameter<double>(name + "_min", std::numeric_limits<double>::quiet_NaN());
  if (std::isfinite(param_min)) {
    if (std::isfinite(min_lower) && param_min < min_lower) {
      lower = min_lower;
      has_lower = true;
      RCLCPP_WARN(
        node.get_logger(), "Parameter %s_min (%f) is less than the feasible minimum (%f).",
        name.c_str(), param_min, min_lower);
    } else if (std::isfinite(max_upper) && param_min > max_upper) {
      lower = max_upper;
      has_lower = true;
      RCLCPP_WARN(
        node.get_logger(), "Parameter %s_min (%f) is greater than the feasible maximum (%f).",
        name.c_str(), param_min, max_upper);
    } else {
      lower = param_min;
      has_lower = true;
    }
  } else if (std::isfinite(min_lower)) {
    lower = min_lower;
    has_lower = true;
  }

  const double param_max =
    node.declare_parameter<double>(name + "_max", std::numeric_limits<double>::quiet_NaN());
  if (std::isfinite(param_max)) {
    if (std::isfinite(min_lower) && param_max < min_lower) {
      upper = min_lower;
      has_upper = true;
      RCLCPP_WARN(
        node.get_logger(), "Parameter %s_max (%f) is less than the feasible minimum (%f).",
        name.c_str(), param_max, min_lower);
    } else if (std::isfinite(max_upper) && param_max > max_upper) {
      upper = max_upper;
      has_upper = true;
      RCLCPP_WARN(
        node.get_logger(), "Parameter %s_max (%f) is greater than the feasible maximum (%f).",
        name.c_str(), param_max, max_upper);
    } else {
      upper = param_max;
      has_upper = true;
    }
  } else if (std::isfinite(max_upper)) {
    upper = max_upper;
    has_upper = true;
  }

  if (has_upper && has_lower && lower > upper) {
    RCLCPP_WARN(
      node.get_logger(), "Parameter %s_max (%f) is less than parameter %s_min (%f).",
      name.c_str(), upper, name.c_str(), lower);
    const double temp = lower;
    lower = upper;
    upper = temp;
  }

  std::ostringstream oss;
  oss << "  " << name << " limit: ";
  if (has_lower) {
    oss << lower << " ";
  } else {
    oss << "(none) ";
  }
  if (has_upper) {
    oss << upper;
  } else {
    oss << "(none)";
  }
  RCLCPP_DEBUG(node.get_logger(), "%s", oss.str().c_str());
}

double VescDriver::CommandLimit::clip(double value)
{
  if (has_lower && value < lower) {
    RCLCPP_INFO_THROTTLE(
      node.get_logger(), *node.get_clock(), 10000,
      "%s command value (%f) below minimum limit (%f), clipping.", name.c_str(), value, lower);
    return lower;
  }
  if (has_upper && value > upper) {
    RCLCPP_INFO_THROTTLE(
      node.get_logger(), *node.get_clock(), 10000,
      "%s command value (%f) above maximum limit (%f), clipping.", name.c_str(), value, upper);
    return upper;
  }
  return value;
}

}  // namespace vesc_driver
