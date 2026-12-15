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

// Pass-through smoothing plugin for MoveIt Servo (Jazzy, moveit_servo 2.12).
//
// Ported from the Humble (Servo 2.5) version, where Servo always runs a smoothing plugin and sends
//   velocity = (smoothed(measured + step) - measured) / publish_period.
// The stock Butterworth filter (coefficient c, which must be > 1) lags a steady ramp by
// c / 2 cycles, so the arm moves at only 1 / (1 + c / 2) of the commanded twist: 0.571 for
// the default c = 1.5 (measured 0.570-0.575 on the Dobot CR5AF sim, 2026-12-10). This plugin
// leaves the commands as they are, so the arm moves at the commanded twist. Select it with
// moveit_servo.smoothing_filter_plugin_name: "arm_api2::PassThroughSmoothing". Input twists
// are then not smoothed: send a smooth command stream.

#include <moveit/online_signal_smoothing/smoothing_base_class.h>
#include <pluginlib/class_list_macros.hpp>

#include <Eigen/Core>

namespace arm_api2
{

class PassThroughSmoothing : public online_signal_smoothing::SmoothingBaseClass
{
public:
  bool initialize(
    rclcpp::Node::SharedPtr /*node*/, moveit::core::RobotModelConstPtr /*robot_model*/,
    size_t /*num_joints*/) override
  {
    return true;
  }

  bool doSmoothing(
    Eigen::VectorXd & /*positions*/, Eigen::VectorXd & /*velocities*/,
    Eigen::VectorXd & /*accelerations*/) override
  {
    return true;
  }

  bool reset(
    const Eigen::VectorXd & /*positions*/, const Eigen::VectorXd & /*velocities*/,
    const Eigen::VectorXd & /*accelerations*/) override
  {
    return true;
  }
};

}  // namespace arm_api2

PLUGINLIB_EXPORT_CLASS(arm_api2::PassThroughSmoothing, online_signal_smoothing::SmoothingBaseClass)
