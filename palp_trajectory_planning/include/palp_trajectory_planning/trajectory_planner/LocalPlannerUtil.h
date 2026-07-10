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
 * Author: Eitan Marder-Eppstein
 *********************************************************************/

#pragma once

#include <memory>

#include <boost/thread.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <palp_trajectory_planning/costmap_2d/Costmap2D.h>

#include <palp_trajectory_planning/trajectory_planner/ros/BaseLocalPlannerROS.h>
#include <palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class LocalPlannerUtil
 * @brief Helper class implementing infrastructure code many local planner implementations may need.
 */
class LocalPlannerUtil {

private:
  std::shared_ptr<costmap_2d::Costmap2D> costmap_;
  std::vector<geometry_msgs::PoseStamped> global_plan_;
  TrajectoryGeneratorConfig config_;
  bool prune_plan_;

public:
  /**
   * @brief  Callback to update the local planner's parameters
   */
  void reconfigureRequest(const TrajectoryGeneratorConfig& config, const bool& prune_plan);

  LocalPlannerUtil() : costmap_(std::make_shared<costmap_2d::Costmap2D>()), prune_plan_(false) {};

  ~LocalPlannerUtil()=default;

  void setCostMap(const costmap_2d::Costmap2D& costmap) {
      *costmap_ = costmap;
  }

  bool getGoalInGlobalFrame(const geometry_msgs::TransformStamped& transform_plan_to_global,
                            geometry_msgs::PoseStamped& goal_pose_in_global_frame);

  //todo why is this called getLocalPlan? Doesn't it return plan in global frame, but prunes to local cost map?
  bool getLocalPlan(const geometry_msgs::TransformStamped& transform_plan_to_global,
                    const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
                    std::vector<geometry_msgs::PoseStamped>& plan_in_global_frame);

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

  bool getPlanFrame(std::string& plan_frame);

  std::shared_ptr<const costmap_2d::Costmap2D> getCostmap();

  TrajectoryGeneratorConfig getTrajectoryGenerationConfig();

  /**
  * @brief  Get the acceleration limits of the robot
  * @return  The acceleration limits of the robot
  */
  Eigen::Vector3f getAccLimits() {
      Eigen::Vector3f acc_limits;
      acc_limits[0] = static_cast<float>(config_.acc_lim_x);
      acc_limits[1] = static_cast<float>(config_.acc_lim_y);
      acc_limits[2] = static_cast<float>(config_.acc_lim_theta);
      return acc_limits;
  }
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
