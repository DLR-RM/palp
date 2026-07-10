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

#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <palp_trajectory_planning/trajectory_planner/LocalPlannerUtil.h>
#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

void LocalPlannerUtil::reconfigureRequest(const TrajectoryGeneratorConfig& config, const bool& prune_plan)
{
    config_ = config;
    prune_plan_ = prune_plan;
}

bool LocalPlannerUtil::setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
    global_plan_ = orig_global_plan;

    return true;
}

bool LocalPlannerUtil::getPlanFrame(std::string& plan_frame) {
    if (global_plan_.empty()) {
        ROS_ERROR_STREAM("Received plan with zero length.");
        ROS_ERROR_STREAM("Can't obtain plan frame.");
        return false;
    }
    plan_frame = global_plan_.front().header.frame_id;

    return true;
}

std::shared_ptr<const costmap_2d::Costmap2D> LocalPlannerUtil::getCostmap() {
  return costmap_;
}

TrajectoryGeneratorConfig LocalPlannerUtil::getTrajectoryGenerationConfig() {
  return config_;
}

bool LocalPlannerUtil::getGoalInGlobalFrame(const geometry_msgs::TransformStamped& transform_plan_to_global,
                                            geometry_msgs::PoseStamped& goal_pose_in_global_frame) {
    if (global_plan_.empty()) {
        ROS_ERROR_STREAM("Received plan with zero length.");
        ROS_ERROR_STREAM("Can't get goal in global frame.");
        return false;
    }

    const geometry_msgs::PoseStamped& goal_pose_in_plan_frame = global_plan_.back();
    tf2::doTransform(goal_pose_in_plan_frame, goal_pose_in_global_frame, transform_plan_to_global);
}

bool LocalPlannerUtil::getLocalPlan(const geometry_msgs::TransformStamped& transform_plan_to_global,
                                    const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
                                    std::vector<geometry_msgs::PoseStamped>& plan_in_global_frame) {
    //get the global plan in our frame
    if(!transformGlobalPlanAndTrimToLocalMap(transform_plan_to_global,
                                             global_plan_,
                                             robot_pose_in_global_frame,
                                             *costmap_,
                                             plan_in_global_frame)) {
        std::cerr << "Could not transform the global plan to the frame of the controller";
        return false;
    }

    if (prune_plan_) {
        prunePlan(robot_pose_in_global_frame, plan_in_global_frame, global_plan_);
    }

    return true;
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
