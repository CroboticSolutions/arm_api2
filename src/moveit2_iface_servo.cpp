// SPDX-License-Identifier: BSD-3-Clause
// Copyright 2024-2026 Crobotic Solutions d.o.o.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/*      Title       : moveit2_iface_servo.cpp
 *      Project     : arm_api2
 *      Created     : 06/08/2025
 *      Author      : Filip Zoric
 *      Contributors: Edgar Welte
 *      Description : MoveIt Servo teleoperation and controller switching.
 */

#include "arm_api2/moveit2_iface.hpp"
#include "moveit2_iface_internal.hpp"
#include <algorithm>
#include <cstdio>
#include <limits>
#include <sstream>
#include <cctype>
#include <cmath>
#include <future>
#include <optional>
#include <vector>
#include <Eigen/Geometry>
#include <tf2/exceptions.hpp>

std::unique_ptr<moveit_servo::Servo> m2Iface::init_servo()
{
  // Humble API: ServoParameters loaded from the node's "moveit_servo.*" params
  servo_parameters_ = moveit_servo::ServoParameters::makeServoParameters(node_);
  if (!servo_parameters_) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load servo parameters!");
    return nullptr;
  }
  RCLCPP_INFO_STREAM(this->get_logger(), "Servo ee_frame_name: " << servo_parameters_->ee_frame_name);

  auto servo = std::make_unique<moveit_servo::Servo>(node_, servo_parameters_, m_pSceneMonitorPtr);
  RCLCPP_INFO(this->get_logger(), "Servo initialized!");
  return servo;
}

void m2Iface::servo_twist_cb(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  latest_twist_cmd_ = *msg;
  new_twist_cmd_ = true;
}

void m2Iface::processServoCommand()
{
  if (!servoPtr || !new_twist_cmd_) {return;}

    // Wait 0.5s after entering servo mode to avoid processing old buffered commands
  auto time_since_servo_entered = (this->now() - servo_entered_time_).seconds();
  if (time_since_servo_entered < 0.5) {
    new_twist_cmd_ = false;
    return;
  }

  new_twist_cmd_ = false;

  bool all_zero = (std::abs(latest_twist_cmd_.twist.linear.x) < 1e-6 &&
    std::abs(latest_twist_cmd_.twist.linear.y) < 1e-6 &&
    std::abs(latest_twist_cmd_.twist.linear.z) < 1e-6 &&
    std::abs(latest_twist_cmd_.twist.angular.x) < 1e-6 &&
    std::abs(latest_twist_cmd_.twist.angular.y) < 1e-6 &&
    std::abs(latest_twist_cmd_.twist.angular.z) < 1e-6);
  if (all_zero) {
    return;
  }

    // Humble Servo is push-based: re-publish the twist on servo's own
    // cartesian_command_in_topic; it computes and publishes joint commands itself
    // (to moveit_servo.command_out_topic).
  if (servo_twist_fwd_pub_) {
    auto fwd = latest_twist_cmd_;
    if (fwd.header.frame_id.empty()) {
      fwd.header.frame_id = EE_LINK_NAME;
    }
    fwd.header.stamp = this->now();
    servo_twist_fwd_pub_->publish(fwd);
  }
}

bool m2Iface::loadController(const std::string & controller_name)
{
  if (!load_controller_client_) {
    RCLCPP_ERROR(this->get_logger(), "load_controller client is not initialized");
    return false;
  }
  if (!load_controller_client_->wait_for_service(std::chrono::seconds(2))) {
    RCLCPP_ERROR(this->get_logger(), "controller_manager/load_controller service not available");
    return false;
  }

  auto request = std::make_shared<controller_manager_msgs::srv::LoadController::Request>();
  request->name = controller_name;
  auto future = load_controller_client_->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "load_controller('%s') timed out", controller_name.c_str());
    return false;
  }

  const auto response = future.get();
  if (!response->ok) {
    RCLCPP_WARN(
                        this->get_logger(),
            "load_controller('%s') returned false; continuing in case it is already loaded",
                        controller_name.c_str());
  }
  return true;
}

bool m2Iface::configureController(const std::string & controller_name)
{
  if (!configure_controller_client_) {
    RCLCPP_ERROR(this->get_logger(), "configure_controller client is not initialized");
    return false;
  }
  if (!configure_controller_client_->wait_for_service(std::chrono::seconds(2))) {
    RCLCPP_ERROR(this->get_logger(),
      "controller_manager/configure_controller service not available");
    return false;
  }

  auto request = std::make_shared<controller_manager_msgs::srv::ConfigureController::Request>();
  request->name = controller_name;
  auto future = configure_controller_client_->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "configure_controller('%s') timed out",
                             controller_name.c_str());
    return false;
  }

  const auto response = future.get();
  if (!response->ok) {
    RCLCPP_WARN(
                        this->get_logger(),
            "configure_controller('%s') returned false; continuing in case it is already configured",
                        controller_name.c_str());
  }
  return true;
}

bool m2Iface::switchControllers(
  const std::vector<std::string> & activate,
  const std::vector<std::string> & deactivate)
{
  if (!switch_controller_client_) {
    RCLCPP_ERROR(this->get_logger(), "switch_controller client is not initialized");
    return false;
  }
  if (!switch_controller_client_->wait_for_service(std::chrono::seconds(2))) {
    RCLCPP_ERROR(this->get_logger(), "controller_manager/switch_controller service not available");
    return false;
  }

  auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
  request->activate_controllers = activate;
  request->deactivate_controllers = deactivate;
  request->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
  request->activate_asap = true;
  request->timeout.sec = 2;
  request->timeout.nanosec = 0;

  auto future = switch_controller_client_->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "switch_controller call timed out");
    return false;
  }

  const auto response = future.get();
  if (!response->ok) {
    RCLCPP_ERROR(
                        this->get_logger(),
            "switch_controller failed (activate=%zu, deactivate=%zu)",
            activate.size(),
            deactivate.size());
    return false;
  }
  return true;
}

bool m2Iface::enterServoControllerMode()
{
  if (!servo_use_forward_position_) {
    return true;
  }
  if (forward_position_controller_active_) {
    return true;
  }
  (void)loadController(servo_forward_controller_);
  (void)configureController(servo_forward_controller_);
  const bool ok = switchControllers({servo_forward_controller_}, {servo_default_controller_});
  if (ok) {
    forward_position_controller_active_ = true;
    RCLCPP_INFO(this->get_logger(), "%s active for SERVO_CTL", servo_forward_controller_.c_str());
  }
  return ok;
}

bool m2Iface::leaveServoControllerMode()
{
  if (!servo_use_forward_position_) {
    return true;
  }
  if (!forward_position_controller_active_) {
    return true;
  }
  (void)loadController(servo_default_controller_);
  (void)configureController(servo_default_controller_);
  const bool ok = switchControllers({servo_default_controller_}, {servo_forward_controller_});
  if (ok) {
    forward_position_controller_active_ = false;
    RCLCPP_INFO(this->get_logger(), "%s restored", servo_default_controller_.c_str());
  }
  return ok;
}
