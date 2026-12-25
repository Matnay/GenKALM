/**
 *  @file landing_controller.cpp
 *  @author Miguel Saavedra (miguel.saaruiz@gmail@gmail.com)
 *  @brief Centre the vehicle over the detected landing pad, descend and land
 *  @version 0.1
 *  @date 05-01-2020
 *
 *  Copyright (c) 2020 Miguel Saavedra
 *
 *  Permission is hereby granted, free of charge, to any person obtaining a copy
 *  of this software and associated documentation files (the "Software"), to deal
 *  in the Software without restriction, including without limitation the rights
 *  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *  copies of the Software, and to permit persons to whom the Software is
 *  furnished to do so, subject to the following conditions:
 *
 *  The above copyright notice and this permission notice shall be included in all
 *  copies or substantial portions of the Software.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *  SOFTWARE.
 */
#include <algorithm>
#include <cmath>
#include <string>

#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <ros/ros.h>

#include "landing_detection/Error.h"
#include "landing_detection/States.h"
#include "landing_detection/pid.h"

class LandingController
{
public:
  LandingController()
    : takeoff_height_(pnh_.param("takeoff_height", 3.5)),
      land_height_(pnh_.param("land_height", 0.5)),
      descent_rate_(pnh_.param("descent_rate", 0.3)),
      centre_tolerance_(pnh_.param("centre_tolerance", 20.0)),
      angle_tolerance_(pnh_.param("angle_tolerance", 5.0)),
      state_timeout_(pnh_.param("state_timeout", 0.5)),
      search_timeout_(pnh_.param("search_timeout", 5.0)),
      auto_arm_(pnh_.param("auto_arm", false)),
      pid_x_(loadPid("pid_x", 0.006, 0.00006, 0.000005, 0.75)),
      pid_y_(loadPid("pid_y", 0.005, 0.00005, 0.000004, 0.75)),
      pid_yaw_(loadPid("pid_yaw", 0.004, 0.00001, 0.000002, 0.35))
  {
    setpoint_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
    error_pub_ = nh_.advertise<landing_detection::Error>("/error", 10);
    arm_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    fcu_sub_ = nh_.subscribe("/mavros/state", 1, &LandingController::fcuCallback, this);
    pose_sub_ = nh_.subscribe("/mavros/local_position/pose", 1, &LandingController::poseCallback, this);
    pad_sub_ = nh_.subscribe("/predicted_states", 1, &LandingController::padCallback, this);
    timer_ = nh_.createTimer(ros::Duration(kPeriod), &LandingController::update, this);
  }

private:
  enum class Phase { TAKEOFF, TRACK, LAND };

  static constexpr double kPeriod = 0.05;  // s, PX4 needs setpoints faster than 2 Hz
  static constexpr double kHeightGain = 1.0;
  static constexpr double kClimbRate = 0.75;  // m/s

  PID loadPid(const std::string& name, double kp, double ki, double kd, double limit)
  {
    return PID(pnh_.param(name + "/kp", kp), pnh_.param(name + "/ki", ki),
               pnh_.param(name + "/kd", kd), pnh_.param(name + "/limit", limit));
  }

  void fcuCallback(const mavros_msgs::State& msg) { fcu_ = msg; }

  void poseCallback(const geometry_msgs::PoseStamped& msg)
  {
    height_ = msg.pose.position.z;
    pose_time_ = ros::Time::now();
  }

  void padCallback(const landing_detection::States& msg)
  {
    pad_ = msg;
    pad_time_ = ros::Time::now();
  }

  void update(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();
    if (pose_time_.isZero() || (now - pose_time_).toSec() > 1.0)
    {
      ROS_WARN_THROTTLE(5, "Waiting for the local position");
      return;  // Without setpoints PX4 triggers its own OFFBOARD failsafe
    }

    if (phase_ == Phase::LAND)
    {
      land();
      return;
    }

    double vx = 0.0, vy = 0.0, yaw_rate = 0.0;
    if (fcu_.mode != "OFFBOARD" || !fcu_.armed)
    {
      if (auto_arm_)
        engage();
      setPhase(Phase::TAKEOFF);
      target_height_ = height_;
    }
    else
    {
      auto_arm_ = false;  // Never take control back from the pilot
      if (phase_ == Phase::TAKEOFF)
      {
        target_height_ = takeoff_height_;
        if (std::abs(height_ - takeoff_height_) < 0.2)
        {
          pad_lost_time_ = now;
          setPhase(Phase::TRACK);
        }
      }
      else if (!pad_time_.isZero() && (now - pad_time_).toSec() < state_timeout_)
      {
        pad_lost_time_ = now;
        track(vx, vy, yaw_rate);
      }
      else
      {
        resetPids();
        ROS_WARN_THROTTLE(2, "Landing pad not visible");
        if ((now - pad_lost_time_).toSec() > search_timeout_)
          target_height_ = takeoff_height_;
      }
    }
    publishSetpoint(vx, vy, yaw_rate);
  }

  void track(double& vx, double& vy, double& yaw_rate)
  {
    landing_detection::Error error;
    error.header = pad_.header;
    error.errorX = pad_.image_width / 2.0 - pad_.Xc;
    error.errorY = pad_.image_height / 2.0 - pad_.Yc;
    error.errorT = -pad_.Theta;
    error_pub_.publish(error);

    // A pixel covers less ground at low altitude, so scale the error to keep the loop gain constant
    const double scale = std::max(0.0, std::min(1.0, height_ / takeoff_height_));
    vx = pid_x_.calculate(error.errorY * scale, kPeriod);
    vy = pid_y_.calculate(error.errorX * scale, kPeriod);
    yaw_rate = pid_yaw_.calculate(error.errorT, kPeriod);

    if (std::hypot(error.errorX, error.errorY) > centre_tolerance_ || std::abs(error.errorT) > angle_tolerance_)
      return;  // Hold the altitude until aligned
    if (height_ <= land_height_)
      setPhase(Phase::LAND);
    else  // Bounded so that the target does not run away from the vehicle
      target_height_ = std::max(target_height_ - descent_rate_ * kPeriod, height_ - 0.5);
  }

  void publishSetpoint(double vx, double vy, double yaw_rate)
  {
    using Target = mavros_msgs::PositionTarget;
    Target setpoint;
    setpoint.header.stamp = ros::Time::now();
    setpoint.header.frame_id = "base_link";
    setpoint.coordinate_frame = Target::FRAME_BODY_NED;  // MAVROS expects x forward, y left, z up
    setpoint.type_mask = Target::IGNORE_PX | Target::IGNORE_PY | Target::IGNORE_PZ | Target::IGNORE_AFX |
                         Target::IGNORE_AFY | Target::IGNORE_AFZ | Target::IGNORE_YAW;
    setpoint.velocity.x = vx;
    setpoint.velocity.y = vy;
    setpoint.velocity.z = std::max(-kClimbRate, std::min(kClimbRate, kHeightGain * (target_height_ - height_)));
    setpoint.yaw_rate = yaw_rate;
    setpoint_pub_.publish(setpoint);
  }

  void engage()
  {
    if (!fcu_.connected || !requestDue())
      return;
    if (fcu_.mode != "OFFBOARD")
    {
      setMode("OFFBOARD");
      return;
    }
    mavros_msgs::CommandBool command;
    command.request.value = true;
    if (!arm_client_.call(command) || !command.response.success)
      ROS_WARN("Arming rejected");
  }

  void land()
  {
    if (fcu_.mode == "AUTO.LAND")
    {
      ROS_INFO("Landing");
      ros::shutdown();
      return;
    }
    if (fcu_.mode != "OFFBOARD")
    {
      setPhase(Phase::TAKEOFF);  // The pilot took over
      return;
    }
    target_height_ = height_;
    publishSetpoint(0.0, 0.0, 0.0);
    if (requestDue())
      setMode("AUTO.LAND");
  }

  void setMode(const std::string& mode)
  {
    mavros_msgs::SetMode command;
    command.request.custom_mode = mode;
    if (!mode_client_.call(command) || !command.response.mode_sent)
      ROS_WARN("Mode %s rejected", mode.c_str());
  }

  // Limits service requests to one per second
  bool requestDue()
  {
    const ros::Time now = ros::Time::now();
    if ((now - request_time_).toSec() < 1.0)
      return false;
    request_time_ = now;
    return true;
  }

  void setPhase(Phase phase)
  {
    if (phase == phase_)
      return;
    static const char* const names[] = {"TAKEOFF", "TRACK", "LAND"};
    ROS_INFO("Phase %s", names[static_cast<int>(phase)]);
    phase_ = phase;
    resetPids();
  }

  void resetPids()
  {
    pid_x_.reset();
    pid_y_.reset();
    pid_yaw_.reset();
  }

  ros::NodeHandle nh_, pnh_{"~"};
  double takeoff_height_, land_height_, descent_rate_, centre_tolerance_, angle_tolerance_;
  double state_timeout_, search_timeout_;
  bool auto_arm_;
  PID pid_x_, pid_y_, pid_yaw_;

  ros::Publisher setpoint_pub_, error_pub_;
  ros::Subscriber fcu_sub_, pose_sub_, pad_sub_;
  ros::ServiceClient arm_client_, mode_client_;
  ros::Timer timer_;

  Phase phase_ = Phase::TAKEOFF;
  mavros_msgs::State fcu_;
  landing_detection::States pad_;
  ros::Time pose_time_, pad_time_, pad_lost_time_, request_time_;
  double height_ = 0.0, target_height_ = 0.0;
};

constexpr double LandingController::kPeriod;
constexpr double LandingController::kHeightGain;
constexpr double LandingController::kClimbRate;

int main(int argc, char** argv)
{
  ros::init(argc, argv, "landing_controller");
  LandingController controller;
  ros::spin();
  return 0;
}
