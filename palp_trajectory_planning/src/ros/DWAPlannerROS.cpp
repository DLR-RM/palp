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

#include <palp_trajectory_planning/trajectory_planner/ros/DWAPlannerROS.h>

#include <cmath>

#include <Eigen/Core>

#include <ros/console.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>

#include <palp_trajectory_planning/costmap_2d/ros/Costmap2DROSParametersAndConfig.h>

#include <palp_trajectory_planning/trajectory_planner/msgs_helpers.h>
#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>
#include <palp_trajectory_planning/trajectory_planner/ros/publisher_helpers.h>
#include <palp_trajectory_planning/trajectory_planner/ros/utilROS.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

void DWAPlannerROS::reconfigureRequest(DWAPlannerROSConfig &config, uint32_t level) {
  boost::mutex::scoped_lock lock(parameter_mutex_);

  palp_trajectory_planning::costmap_2d::Costmap2DROSConfig costmap_2d_ros_config;
  palp_trajectory_planning::costmap_2d::getConfig(config, costmap_2d_ros_config);
  costmap_ros_->reconfigure(costmap_2d_ros_config);

  LocalPlannerUtilROSConfig local_planner_util_ros_config;
    populateLocalPlannerUtilROSConfig(config, local_planner_util_ros_config);
  local_planner_util_ros_->reconfigureRequest(local_planner_util_ros_config);

  DWAPlannerConfig dwa_planner_config;
    populateDWAPlannerConfig(config, dwa_planner_config);
  dwa_planner_->reconfigureRequest(dwa_planner_config);

  OdometryHelperROSConfig odometry_helper_ros_config;
    populateOdometryHelperROSConfig(config, odometry_helper_ros_config);
  odometry_helper_ros_->reconfigureRequest(odometry_helper_ros_config);

  velocity_command_low_pass_filter.k_alpha = config.velocity_command_lp_alpha;
  
  parameters_->fromConfig(config);

  ROS_INFO_STREAM("Parameters updated:\n" << *parameters_);
}

DWAPlannerROS::DWAPlannerROS() : initialized_(false), last_path_update_(0.0) {}

void DWAPlannerROS::initialize(ros::NodeHandle node_handle,
                               std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                               std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros) {
if (! isInitialized()) {
  costmap_ros_ = costmap_ros;

  auto local_planner_util = std::make_shared<LocalPlannerUtil>();
  local_planner_util->setCostMap(costmap_ros->getCostmap());
  local_planner_util_ros_ = std::make_shared<LocalPlannerUtilROS>();
  local_planner_util_ros_->initialize(node_handle, tf_buffer, local_planner_util);

  odometry_helper_ros_ = std::make_shared<OdometryHelperROS>(node_handle, tf_buffer);

  dwa_planner_ = std::make_shared<DWAPlanner>(local_planner_util);

  g_plan_pub_ = node_handle.advertise<nav_msgs::Path>("global_plan", 1);
  l_plan_pub_ = node_handle.advertise<nav_msgs::Path>("local_plan", 1);

  map_viz_.initialize(node_handle,
                      local_planner_util_ros_,
                      boost::bind(&DWAPlanner::getCellCosts, dwa_planner_, _1, _2, _3, _4, _5, _6));
  traj_cloud_pub_ = node_handle.advertise<sensor_msgs::PointCloud2>("trajectory_cloud", 1);

  ros::NodeHandle private_node_handle{"~"};
  parameters_ = std::make_shared<DWAPlannerROSParameters>(private_node_handle);
  ROS_WARN_STREAM("Parameters set: \n" << *parameters_);

  reconfig_server_ = std::make_shared<dynamic_reconfigure::Server<DWAPlannerROSConfig>>(private_node_handle);
  dynamic_reconfigure::Server<DWAPlannerROSConfig>::CallbackType cb = boost::bind(&DWAPlannerROS::reconfigureRequest, this, _1, _2);
  reconfig_server_->setCallback(cb);

  initialized_ = true;
}
else{
  ROS_WARN("This planner has already been initialized, doing nothing.");
}
}

bool DWAPlannerROS::setPlanForNewGoal(const nav_msgs::Path& orig_global_plan) {
if (! isInitialized()) {
  ROS_ERROR("This planner has not been initialized, please call initialize() before using this planner");
  return false;
}

velocity_command_low_pass_filter.resetFilter();

ROS_INFO("Got plan to new goal");
if (dwa_planner_->setPlanForNewGoal(orig_global_plan.poses)) {
    last_path_update_ = orig_global_plan.header.stamp;
    return true;
} else {
    return false;
}
}

bool DWAPlannerROS::updatePlanForCurrentGoal(const nav_msgs::Path& plan) {
ROS_INFO("Update plan to current goal");
if (dwa_planner_->setPlanForNewGoal(plan.poses)) {
    last_path_update_ = plan.header.stamp;
    return true;
} else {
    return false;
}
}

bool DWAPlannerROS::isGoalReached(double& current_distance_to_goal) {
    return local_planner_util_ros_->isGoalReached(current_distance_to_goal);
}

void DWAPlannerROS::publishTrajectoryAsPlan(std::vector<geometry_msgs::PoseStamped>& path) {
publishPlan(path, l_plan_pub_);
}

void DWAPlannerROS::publishGlobalPlan(std::vector<geometry_msgs::PoseStamped>& path) {
publishPlan(path, g_plan_pub_);
}

bool DWAPlannerROS::dwaComputeVelocityCommands(geometry_msgs::PoseStamped &global_pose, geometry_msgs::Twist& cmd_vel) {
// dynamic window sampling approach to get useful velocity commands
if(! isInitialized()){
  ROS_ERROR("This planner has not been initialized, please call initialize() before using this planner");
  return false;
}

geometry_msgs::PoseStamped robot_vel;
odometry_helper_ros_->odometry_helper.getRobotVel(robot_vel);

/* For timing uncomment
struct timeval start, end;
double start_t, end_t, t_diff;
gettimeofday(&start, NULL);
*/

//compute what trajectory to drive along
geometry_msgs::PoseStamped drive_cmds;
drive_cmds.header.frame_id = costmap_ros_->getBaseFrameID();

// call with updated footprint
auto all_explored = std::make_shared<std::vector<Trajectory>>();
Trajectory path = dwa_planner_->findBestPath(global_pose, robot_vel, drive_cmds, all_explored);
//ROS_ERROR("Best: %.2f, %.2f, %.2f, %.2f", path.xv_, path.yv_, path.thetav_, path.cost_);

map_viz_.publishCostCloud();
publishTrajectories(*all_explored, costmap_ros_->getGlobalFrameID(), traj_cloud_pub_);

/* For timing uncomment
gettimeofday(&end, NULL);
start_t = start.tv_sec + double(start.tv_usec) / 1e6;
end_t = end.tv_sec + double(end.tv_usec) / 1e6;
t_diff = end_t - start_t;
ROS_INFO("Cycle time: %.9f", t_diff);
*/

//pass along drive commands
cmd_vel.linear.x = drive_cmds.pose.position.x;
cmd_vel.linear.y = drive_cmds.pose.position.y;
cmd_vel.angular.z = tf::getYaw(drive_cmds.pose.orientation);

//if we cannot setPosition... tell someone
std::vector<geometry_msgs::PoseStamped> local_plan;
if(path.cost_ < 0) {
  ROS_DEBUG_NAMED("dwa_local_planner",
      "The dwa local planner failed to find a valid plan, cost functions discarded all candidates. This can mean there is an obstacle too close to the robot.");
  local_plan.clear();
    publishTrajectoryAsPlan(local_plan);
  return false;
}

ROS_DEBUG_NAMED("dwa_local_planner", "A valid velocity command of (%.2f, %.2f, %.2f) was found for this cycle.",
                cmd_vel.linear.x, cmd_vel.linear.y, cmd_vel.angular.z);

// Fill out the local plan
for(unsigned int i = 0; i < path.getPointsSize(); ++i) {
  double p_x, p_y, p_th;
  path.getPoint(i, p_x, p_y, p_th);

  geometry_msgs::PoseStamped p;
  p.header.frame_id = costmap_ros_->getGlobalFrameID();
  p.header.stamp = ros::Time::now();
  p.pose.position.x = p_x;
  p.pose.position.y = p_y;
  p.pose.position.z = 0.0;
  tf::Quaternion q;
  q.setRPY(0, 0, p_th);
  tf::quaternionTFToMsg(q, p.pose.orientation);
  local_plan.push_back(p);
}

//publish information to the visualizer

    publishTrajectoryAsPlan(local_plan);
return true;
}

bool DWAPlannerROS::computeVelocityCommands(geometry_msgs::Twist& cmd_vel) {
    boost::mutex::scoped_lock lock(parameter_mutex_);

    // dispatches to either dwa sampling control or stop and rotate control, depending on whether we have been close enough to goal
    geometry_msgs::PoseStamped current_pose;
    if (!local_planner_util_ros_->getRobotPoseInGlobalFrame(current_pose)) {
      ROS_ERROR("Could not get robot pose");
      return false;
    }
    std::vector<geometry_msgs::PoseStamped> transformed_plan;
    if (!local_planner_util_ros_->getLocalPlan(current_pose, transformed_plan)) {
      ROS_ERROR("Could not get local plan");
      return false;
    }

    //if the global plan passed in is empty... we won't do anything
    if(transformed_plan.empty()) {
      ROS_WARN_NAMED("dwa_local_planner", "Received an empty transformed plan.");
      return false;
    }
    ROS_DEBUG_NAMED("dwa_local_planner", "Received a transformed plan with %zu points.", transformed_plan.size());

    dwa_planner_->updatePlanAndLocalCosts(current_pose, transformed_plan, costmap_ros_->getRobotFootprint());

    geometry_msgs::Twist dwa_velocity_command;
    if (dwaComputeVelocityCommands(current_pose, dwa_velocity_command)) {
        cmd_vel = velocity_command_low_pass_filter.filter(dwa_velocity_command);
        publishGlobalPlan(transformed_plan);
        return true;
    } else {
        ROS_WARN_NAMED("dwa_local_planner", "DWA planner failed to produce path.");
        std::vector<geometry_msgs::PoseStamped> empty_plan;
        publishGlobalPlan(empty_plan);
        return false;
    }
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
