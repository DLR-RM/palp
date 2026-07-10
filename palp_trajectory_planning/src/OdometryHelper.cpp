/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: TKruse
 *********************************************************************/

#include <palp_trajectory_planning/trajectory_planner/OdometryHelper.h>

#include <tf/LinearMath/Quaternion.h>
#include <tf/transform_datatypes.h>

#include <palp_trajectory_planning/trajectory_planner/msgs_helpers.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {



void OdometryHelper::reconfigure(const double& lp_alpha, const double& odometry_cutoff, const bool& ignore_odometry) {
    boost::mutex::scoped_lock lock(odometry_mutex_);
    lp_alpha_ = lp_alpha;
    odometry_cutoff_ = odometry_cutoff;
    ignore_odometry_ = ignore_odometry;
}

void OdometryHelper::odometryCallback(const nav_msgs::Odometry& msg) {
    //wpantilt_e assume that the odometry is published in robot frame
    boost::mutex::scoped_lock lock(odometry_mutex_);

    if (calculateLinearNorm(msg.twist.twist) < odometry_cutoff_) {
        base_odometry_.twist.twist.linear = getZeroTwist().linear;
    } else {
        base_odometry_.twist.twist.linear.x = lp_alpha_ * msg.twist.twist.linear.x +
                                              (1.0 - lp_alpha_) * base_odometry_.twist.twist.linear.x;
        base_odometry_.twist.twist.linear.y = lp_alpha_ * msg.twist.twist.linear.y +
                                              (1.0 - lp_alpha_) * base_odometry_.twist.twist.linear.y;
    }

    if (calculateAngularNorm(msg.twist.twist) < odometry_cutoff_) {
        base_odometry_.twist.twist.angular = getZeroTwist().angular;
    } else {
        base_odometry_.twist.twist.angular.z = lp_alpha_ * msg.twist.twist.angular.z +
                                               (1.0 - lp_alpha_) * base_odometry_.twist.twist.angular.z;
    }

    base_odometry_.child_frame_id = msg.child_frame_id;
    base_odometry_.header.frame_id = msg.header.frame_id;
}

//copy over the odometry information
void OdometryHelper::getOdometry(nav_msgs::Odometry& base_odometry) {
  {
      boost::mutex::scoped_lock lock(odometry_mutex_);
      base_odometry = base_odometry_;
  }

  if (ignore_odometry_) {
      base_odometry.twist.twist.linear.x = 0.0;
      base_odometry.twist.twist.linear.y = 0.0;
      base_odometry.twist.twist.linear.z = 0.0;
      base_odometry.twist.twist.angular.x = 0.0;
      base_odometry.twist.twist.angular.y = 0.0;
      base_odometry.twist.twist.angular.z = 0.0;
  }
}

void OdometryHelper::getRobotVel(geometry_msgs::PoseStamped& robot_vel) {
  // Set current velocities from odometry
  geometry_msgs::Twist global_vel;
  {
    boost::mutex::scoped_lock lock(odometry_mutex_);
    global_vel.linear.x = base_odometry_.twist.twist.linear.x;
    global_vel.linear.y = base_odometry_.twist.twist.linear.y;
    global_vel.angular.z = base_odometry_.twist.twist.angular.z;

    robot_vel.header.frame_id = base_odometry_.child_frame_id;
  }

  if (ignore_odometry_) {
      robot_vel.pose.position.x = 0.0;
      robot_vel.pose.position.y = 0.0;
      robot_vel.pose.position.z = 0.0;
      robot_vel.pose.orientation.x = 0.0;
      robot_vel.pose.orientation.y = 0.0;
      robot_vel.pose.orientation.z = 0.0;
      robot_vel.pose.orientation.w = 1.0;
  } else {
      robot_vel.pose.position.x = global_vel.linear.x;
      robot_vel.pose.position.y = global_vel.linear.y;
      robot_vel.pose.position.z = 0;
      tf::Quaternion q;
      q.setRPY(0, 0, global_vel.angular.z);
      tf::quaternionTFToMsg(q, robot_vel.pose.orientation);
  }

  robot_vel.header.stamp = ros::Time();
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
