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
#ifndef BASE_LOCAL_PLANNER_GOAL_FUNCTIONS_H_
#define BASE_LOCAL_PLANNER_GOAL_FUNCTIONS_H_

//std
#include <string>
#include <cmath>

// ros
#include <angles/angles.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>

// tf2
#include "tf2_ros/buffer.h"

// costmap_2d
#include <palp_trajectory_planning/costmap_2d/Costmap2D.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
* @brief  return squared distance to check if the goal position has been achieved
* @param  global_pose The pose of the robot in the global frame
* @param  goal_x The desired x value for the goal
* @param  goal_y The desired y value for the goal
* @return distance to goal
*/
double getGoalPositionDistance(const geometry_msgs::PoseStamped& global_pose, double goal_x, double goal_y);

//! wraps @ref getGoalPositionDistance
inline double getGoalPositionDistance(const geometry_msgs::PoseStamped& global_pose,
                               const geometry_msgs::PoseStamped  goal_pose) {
    return getGoalPositionDistance(global_pose, goal_pose.pose.position.x, goal_pose.pose.position.y);
}

/**
* @brief  return angle difference to goal to check if the goal orientation has been achieved
* @param  global_pose The pose of the robot in the global frame
* @param  goal_x The desired x value for the goal
* @param  goal_y The desired y value for the goal
* @return angular difference
*/
double getGoalOrientationAngleDifference(const geometry_msgs::PoseStamped& global_pose, double goal_th);

/**
* @brief  Trim off parts of the global plan that are far enough behind the robot
* @param global_pose The pose of the robot in the global frame
* @param plan The plan to be pruned
* @param global_plan The plan to be pruned in the frame of the planner
*/
void prunePlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& plan, std::vector<geometry_msgs::PoseStamped>& global_plan);

/**
* @brief  Transforms the global plan of the robot from the planner frame to the frame of the costmap (global frame)
* and trims plan to the expansion of the costmap.
*
* @param transform_plan_to_global transformation from plan frame to global frame
* @param global_plan_in_plan_frame The plan to be transformed
* @param robot_pose The pose of the robot in the global frame (same as costmap)
* @param costmap A reference to the costmap being used so the window size for transforming can be computed
* @param global_frame The frame to transform the plan to
* @param plan_trimmed_to_local_map_in_global_frame Populated with the transformed plan
*/
bool transformGlobalPlanAndTrimToLocalMap(
        const geometry_msgs::TransformStamped& transform_plan_to_global,
        const std::vector<geometry_msgs::PoseStamped>& global_plan_in_plan_frame,
        const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
        const costmap_2d::Costmap2D& costmap,
        std::vector<geometry_msgs::PoseStamped>& plan_trimmed_to_local_map_in_global_frame);

/**
 * @brief A simple iterator over the path that returns the closest pose based on distance in x,y plane
 *
 * @param plan
 * @param robot_pose
 * @param closest_pose
 * @param index_closest_pose
 *
 * @return returns false if path has zero length, true otherwise
 */
bool getClosestPoseInPath(const std::vector<geometry_msgs::PoseStamped>& plan,
                          const geometry_msgs::PoseStamped& robot_pose,
                          geometry_msgs::PoseStamped& closest_pose,
                          size_t& index_closest_pose);

inline bool getClosestPoseInPath(const std::vector<geometry_msgs::PoseStamped>& plan,
                          const geometry_msgs::PoseStamped& robot_pose,
                          geometry_msgs::PoseStamped& closest_pose) {
    size_t _;
    return getClosestPoseInPath(plan, robot_pose, closest_pose, _);
}

inline bool getClosestPoseInPath(const std::vector<geometry_msgs::PoseStamped>& plan,
                          const geometry_msgs::PoseStamped& robot_pose,
                          size_t& index_closest_pose) {
    geometry_msgs::PoseStamped _;
    return getClosestPoseInPath(plan, robot_pose, _, index_closest_pose);
}

/**
 * @brief return the last pose along path that is within the speicified look ahead distance
 *
 * @param plan
 * @param robot_pose
 * @param look_ahead_distance
 * @param pose_along_path
 *
 * @return returns false is path is empty, true otherwise
 */
bool getPoseAlongPath(const std::vector<geometry_msgs::PoseStamped>& plan,
                      const geometry_msgs::PoseStamped& robot_pose,
                      const float& look_ahead_distance,
                      geometry_msgs::PoseStamped& pose_along_path);

/**
 * @brief  Returns last pose in plan as goal in global frame
 *
 * @param transform_plan_to_global
 * @param global_plan_in_plan_frame
 * @param goal_pose_in_global_frame
 * @return True if achieved, false otherwise
 */
bool getGoalPose(const geometry_msgs::TransformStamped& transform_plan_to_global,
                 const std::vector<geometry_msgs::PoseStamped>& global_plan_in_plan_frame,
                 geometry_msgs::PoseStamped& goal_pose_in_global_frame);

/**
 * @brief  Check if the goal pose has been achieved
 *
 * @param transform_plan_to_global
 * @param global_plan_in_plan_frame The plan being followed
 * @param robot_pose_in_global_frame
 * @param base_odom The current odometry information for the robot
 * @param rot_stopped_vel The rotational velocity below which the robot is considered stopped
 * @param trans_stopped_vel The translational velocity below which the robot is considered stopped
 * @param xy_goal_tolerance The translational tolerance on reaching the goal
 * @param yaw_goal_tolerance The rotational tolerance on reaching the goal
 * @return True if achieved, false otherwise
*/
bool isGoalReached(const geometry_msgs::TransformStamped& transform_plan_to_global,
                   const std::vector<geometry_msgs::PoseStamped>& global_plan_in_plan_frame,
                   const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
                   const nav_msgs::Odometry& base_odom,
                   double rot_stopped_vel,
                   double trans_stopped_vel,
                   double xy_goal_tolerance,
                   double yaw_goal_tolerance);

/**
* @brief  Check whether the robot is stopped or not
* @param base_odom The current odometry information for the robot
* @param rot_stopped_velocity The rotational velocity below which the robot is considered stopped
* @param trans_stopped_velocity The translational velocity below which the robot is considered stopped
* @return True if the robot is stopped, false otherwise
*/
bool stopped(const nav_msgs::Odometry& base_odom,
  const double& rot_stopped_velocity,
  const double& trans_stopped_velocity);

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning

#endif
