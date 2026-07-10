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

#pragma once

// std
#include <memory>

// boost
#include <boost/thread.hpp>

// ros
#include <angles/angles.h>
#include <dynamic_reconfigure/server.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>

// tf2
#include "tf2_ros/buffer.h"

// costmap2d
#include <palp_trajectory_planning/costmap_2d/ros/Costmap2DROS.h>

// trajectory planner
#include <palp_trajectory_planning/trajectory_planner/ros/BaseLocalPlannerROS.h>
#include <palp_trajectory_planning/trajectory_planner/ros/LatchedStopRotateControllerROS.h>
#include <palp_trajectory_planning/trajectory_planner/DWAPlanner.h>
#include <palp_trajectory_planning/trajectory_planner/ros/OdometryHelperROS.h>
#include <palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h>
#include <palp_trajectory_planning/trajectory_planner/VelocityCommandLowPassFilter.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
* @class DWAPlannerROS
* @brief ROS Wrapper for the DWAPlanner that adheres to the
* BaseLocalPlannerROS interface and can be used as a plugin for move_base.
*/
class DWAPlannerROS : public BaseLocalPlannerROS {
public:
  /**
   * @brief  Constructor for DWAPlannerROS wrapper
   */
  DWAPlannerROS();

  /**
   * @brief  Constructs the ros wrapper
   * @param node_handle
   * @param tf_buffer A pointer to a tf2_ros::Buffer
   * @param costmap The cost map to use for assigning costs to trajectories
   */
  void initialize(ros::NodeHandle node_handle,
                  std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros) override;

  /**
   * @brief  Destructor for the wrapper
   */
  ~DWAPlannerROS()=default;

  //! updates the cost map, call before computing velocity commands
  void setCostMap(const costmap_2d::Costmap2D& costmap) {
      local_planner_util_ros_->setCostMap(costmap);
  }

  ros::Time getLastCostMapUpdate() {
      return local_planner_util_ros_->getCostmap()->getStamp();
  }

  /**
   * @brief  Given the current position, orientation, and velocity of the robot,
   * compute velocity commands to send to the base
   * @param cmd_vel Will be filled with the velocity command to be passed to the robot base
   * @return True if a valid trajectory was found, false otherwise
   */
  bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel) override;

  /**
   * @brief Set the plan for a new goal that the local planner is following. This will reset all internal states.
   * @param orig_global_plan The plan to pass to the controller
   * @return True if the plan was updated successfully, false otherwise
   */
  bool setPlanForNewGoal(const nav_msgs::Path& orig_global_plan) override;

  /**
   * @brief Update the plan for the current goal that the local planner is following. This will only conditionally
   * reset internal states.
   * @param orig_global_plan The updated  plan to pass to the local planner
   * @return True if the plan was updated successfully, false otherwise
   */
  bool updatePlanForCurrentGoal(const nav_msgs::Path& plan) override;

  ros::Time getLastPathUpdate() {
      return last_path_update_;
  }

  /**
   * @brief  Check if the goal pose has been achieved
   * @param current_distance_to_goal current distance to goal, set to -1 if distance could not be obtained.
   * @return True if achieved, false otherwise
   */
  bool isGoalReached(double& current_distance_to_goal) override;

  bool isInitialized() {
    return initialized_;
  }

private:
  /**
   * @brief  Given the current position, orientation, and velocity of the robot,
   * compute velocity commands to send to the base, using dynamic window approach
   * @param cmd_vel Will be filled with the velocity command to be passed to the robot base
   * @return True if a valid trajectory was found, false otherwise
   */
  bool dwaComputeVelocityCommands(geometry_msgs::PoseStamped& global_pose, geometry_msgs::Twist& cmd_vel);

  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros_;
  std::shared_ptr<OdometryHelperROS> odometry_helper_ros_;

  std::shared_ptr<DWAPlanner> dwa_planner_;
  BodyVelocityCommandLowPassFilter velocity_command_low_pass_filter;

  ros::Time last_path_update_;

  void publishTrajectoryAsPlan(std::vector<geometry_msgs::PoseStamped>& path);
  void publishGlobalPlan(std::vector<geometry_msgs::PoseStamped>& path);
  ros::Publisher g_plan_pub_;
  ros::Publisher l_plan_pub_;

  ///< @brief The map grid visualizer for outputting the potential field generated by the cost function
  MapGridVisualizerROS map_viz_;
  ros::Publisher traj_cloud_pub_;

  void reconfigureRequest(DWAPlannerROSConfig &config, uint32_t level);
  std::shared_ptr<dynamic_reconfigure::Server<DWAPlannerROSConfig>> reconfig_server_;
  std::shared_ptr<DWAPlannerROSParameters> parameters_;
  mutable boost::mutex parameter_mutex_;

  bool initialized_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
