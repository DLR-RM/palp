/*********************************************************************
*
* Software License Agreement (BSD License)
*
*  Copyright (c) 2009, Willow Garage, Inc.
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
* Author: Eitan Marder-Eppstein
*********************************************************************/

#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>

// Boost
#include "boost/range/irange.hpp"

#include <tf/LinearMath/Matrix3x3.h>
#include <tf/transform_datatypes.h>

#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

#ifdef _MSC_VER
#define GOAL_ATTRIBUTE_UNUSED
#else
#define GOAL_ATTRIBUTE_UNUSED __attribute__ ((unused))
#endif

namespace palp_trajectory_planning {
namespace trajectory_planner {

double getGoalPositionDistance(const geometry_msgs::PoseStamped& global_pose, double goal_x, double goal_y) {
return hypot(goal_x - global_pose.pose.position.x, goal_y - global_pose.pose.position.y);
}

double getGoalOrientationAngleDifference(const geometry_msgs::PoseStamped& global_pose, double goal_th) {
double yaw = tf::getYaw(global_pose.pose.orientation);
return angles::shortest_angular_distance(yaw, goal_th);
}

void prunePlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& plan, std::vector<geometry_msgs::PoseStamped>& global_plan){
ROS_ASSERT(global_plan.size() >= plan.size());
std::vector<geometry_msgs::PoseStamped>::iterator it = plan.begin();
std::vector<geometry_msgs::PoseStamped>::iterator global_it = global_plan.begin();
while(it != plan.end()){
  const geometry_msgs::PoseStamped& w = *it;
  // Fixed error bound of 2 meters for now. Can reduce to a portion of the map size or based on the resolution
  double x_diff = global_pose.pose.position.x - w.pose.position.x;
  double y_diff = global_pose.pose.position.y - w.pose.position.y;
  double distance_sq = x_diff * x_diff + y_diff * y_diff;
  if(distance_sq < 1){
    ROS_DEBUG("Nearest waypoint to <%f, %f> is <%f, %f>\n", global_pose.pose.position.x, global_pose.pose.position.y, w.pose.position.x, w.pose.position.y);
    break;
  }
  it = plan.erase(it);
  global_it = global_plan.erase(global_it);
}
}

bool transformGlobalPlanAndTrimToLocalMap(
        const geometry_msgs::TransformStamped& transform_plan_to_global,
        const std::vector<geometry_msgs::PoseStamped>& global_plan_in_plan_frame,
        const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
        const costmap_2d::Costmap2D& costmap,
        std::vector<geometry_msgs::PoseStamped>& plan_trimmed_to_local_map_in_global_frame) {
    plan_trimmed_to_local_map_in_global_frame.clear();

    if (global_plan_in_plan_frame.empty()) {
        ROS_ERROR("Received plan with zero length");
        return false;
    }

    //let's get the pose of the robot in the frame of the plan
    const geometry_msgs::TransformStamped transform_global_to_plan =
            tf2_helpers::getInverseTransform(transform_plan_to_global);
    geometry_msgs::PoseStamped robot_pose_in_plan_frame;
    tf2::doTransform(robot_pose_in_global_frame, robot_pose_in_plan_frame, transform_global_to_plan);

    //we'll discard points on the plan that are outside the local costmap
    double dist_threshold = std::max(costmap.getSizeInCellsX() * costmap.getResolution() / 2.0,
                                     costmap.getSizeInCellsY() * costmap.getResolution() / 2.0);
    unsigned int i = 0;
    double squared_dist_threshold = dist_threshold * dist_threshold;
    double squared_dist = 0;
    //we need to loop to a point on the plan that is within a certain distance of the robot
    while(i < (unsigned int)global_plan_in_plan_frame.size()) {
        double x_diff = robot_pose_in_plan_frame.pose.position.x - global_plan_in_plan_frame[i].pose.position.x;
        double y_diff = robot_pose_in_plan_frame.pose.position.y - global_plan_in_plan_frame[i].pose.position.y;
        squared_dist = x_diff * x_diff + y_diff * y_diff;
        if (squared_dist <= squared_dist_threshold) {
            break;
        }
        ++i;
    }

    geometry_msgs::PoseStamped newer_pose;
    //now we'll transform until points are outside our distance threshold
    while(i < (unsigned int)global_plan_in_plan_frame.size() && squared_dist <= squared_dist_threshold) {
        const geometry_msgs::PoseStamped& pose = global_plan_in_plan_frame[i];
        tf2::doTransform(pose, newer_pose, transform_plan_to_global);
        plan_trimmed_to_local_map_in_global_frame.push_back(newer_pose);

        double x_diff = robot_pose_in_plan_frame.pose.position.x - global_plan_in_plan_frame[i].pose.position.x;
        double y_diff = robot_pose_in_plan_frame.pose.position.y - global_plan_in_plan_frame[i].pose.position.y;
        squared_dist = x_diff * x_diff + y_diff * y_diff;

        ++i;
    }

    return true;
}

bool getClosestPoseInPath(const std::vector<geometry_msgs::PoseStamped>& plan,
                          const geometry_msgs::PoseStamped& robot_pose,
                          geometry_msgs::PoseStamped& closest_pose,
                          size_t& index_closest_pose) {
    if (plan.empty()) {
        return false;
    }

    double min_squared_distance = std::numeric_limits<double>::infinity();
    for (auto i : boost::irange(0, static_cast<int>(plan.size()))) {
        const double x_diff = robot_pose.pose.position.x - plan[i].pose.position.x;
        const double y_diff = robot_pose.pose.position.y - plan[i].pose.position.y;
        const double squared_distance = x_diff * x_diff + y_diff * y_diff;

        if (squared_distance < min_squared_distance) {
            min_squared_distance = squared_distance;
            index_closest_pose = static_cast<size_t>(i);
            closest_pose = plan[i];
        }
    }

    return true;
}

bool getPoseAlongPath(const std::vector<geometry_msgs::PoseStamped>& plan,
                      const geometry_msgs::PoseStamped& robot_pose,
                      const float& look_ahead_distance,
                      geometry_msgs::PoseStamped& pose_along_path) {
    if (plan.empty()) {
        return false;
    }

    // we initialize pose_along_path to be the closest pose, in case that no other pose is within
    // the look ahead distance
    size_t index_closest_pose;
    if (!getClosestPoseInPath(plan, robot_pose, pose_along_path, index_closest_pose)) {
        return false;
    }

    // if the last element is closer than the look ahead distance, we return the last element
    {
        const double x_diff = robot_pose.pose.position.x - plan.back().pose.position.x;
        const double y_diff = robot_pose.pose.position.y - plan.back().pose.position.y;
        const double squared_distance = x_diff * x_diff + y_diff * y_diff;
        if (squared_distance < look_ahead_distance * look_ahead_distance) {
            pose_along_path = plan.back();
            return false;
        }
    }

    for (auto i : boost::irange(static_cast<int>(index_closest_pose), static_cast<int>(plan.size()))) {
        const double x_diff = robot_pose.pose.position.x - plan[i].pose.position.x;
        const double y_diff = robot_pose.pose.position.y - plan[i].pose.position.y;
        const double squared_distance = x_diff * x_diff + y_diff * y_diff;

        if (squared_distance < look_ahead_distance * look_ahead_distance) {
            pose_along_path = plan[i];
        } else {
            break;
        }
    }

    return true;
}

bool getGoalPose(const geometry_msgs::TransformStamped& transform_plan_to_global,
                 const std::vector<geometry_msgs::PoseStamped>& global_plan_in_plan_frame,
                 geometry_msgs::PoseStamped& goal_pose_in_global_frame) {
    if (global_plan_in_plan_frame.empty()) {
        ROS_ERROR("Received plan with zero length");
        return false;
    }

    const geometry_msgs::PoseStamped& goal_pose_in_plan_frame = global_plan_in_plan_frame.back();
    tf2::doTransform(goal_pose_in_plan_frame, goal_pose_in_global_frame, transform_plan_to_global);

    return true;
}

bool isGoalReached(const geometry_msgs::TransformStamped& transform_plan_to_global,
                   const std::vector<geometry_msgs::PoseStamped>& global_plan_in_plan_frame,
                   const nav_msgs::Odometry& base_odom,
                   const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
                   double rot_stopped_vel,
                   double trans_stopped_vel,
                   double xy_goal_tolerance,
                   double yaw_goal_tolerance) {
    //we assume the global goal is the last point in the global plan
    geometry_msgs::PoseStamped goal_pose_in_global_frame;
    getGoalPose(transform_plan_to_global, global_plan_in_plan_frame, goal_pose_in_global_frame);

    double goal_x = goal_pose_in_global_frame.pose.position.x;
    double goal_y = goal_pose_in_global_frame.pose.position.y;
    double goal_th = tf::getYaw(goal_pose_in_global_frame.pose.orientation);

    //check to see if we've reached the goal position
    if(getGoalPositionDistance(robot_pose_in_global_frame, goal_x, goal_y) <= xy_goal_tolerance) {
      //check to see if the goal orientation has been reached
      if(fabs(getGoalOrientationAngleDifference(robot_pose_in_global_frame, goal_th)) <= yaw_goal_tolerance) {
        //make sure that we're actually stopped before returning success
        if(stopped(base_odom, rot_stopped_vel, trans_stopped_vel))
          return true;
      }
    }

    return false;
}

bool stopped(const nav_msgs::Odometry& base_odom,
  const double& rot_stopped_velocity, const double& trans_stopped_velocity){
return fabs(base_odom.twist.twist.angular.z) <= rot_stopped_velocity
  && fabs(base_odom.twist.twist.linear.x) <= trans_stopped_velocity
  && fabs(base_odom.twist.twist.linear.y) <= trans_stopped_velocity;
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
