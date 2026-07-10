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

#ifndef ABSTRACT_LOCAL_PLANNER_ODOM_H_
#define ABSTRACT_LOCAL_PLANNER_ODOM_H_

// std
#include <memory>

// boost
#include <boost/thread.hpp>

// tf2
#include "tf2_ros/buffer.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"
#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

// costmap_2d
#include <palp_trajectory_planning/costmap_2d/Costmap2D.h>

// trajectory_planner
#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>
#include <palp_trajectory_planning/trajectory_planner/LocalPlannerUtil.h>
#include <palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class LocalPlannerUtilROS
 * @brief Helper class implementing infrastructure code many local planner implementations may need.
 */
class LocalPlannerUtilROS {
    public:
    LocalPlannerUtilROS() : initialized_(false) {}

    ~LocalPlannerUtilROS()=default;

    void initialize(
          ros::NodeHandle node_handle,
          std::shared_ptr<tf2_ros::Buffer> tf_buffer,
          std::shared_ptr<LocalPlannerUtil> local_planner_util) {
      if(!initialized_) {
          tf_buffer_ = tf_buffer;
          local_planner_util_ = local_planner_util;
          parameters_ = std::make_shared<LocalPlannerUtilROSParameters>(ros::NodeHandle("~"));
          parameters_->fromParamServer();
          initialized_ = true;
      }
      else{
          ROS_WARN("Planner utils have already been initialized, doing nothing.");
      }
    }

    /**
     * @brief Get the pose of the robot in the global frame of the costmap
     *
     * @param robot_pose_in_global_frame Will be set to the pose of the robot in the global frame of the costmap
     * @return True if the pose was set successfully, false otherwise
     */
    bool getRobotPoseInGlobalFrame(geometry_msgs::PoseStamped& robot_pose_in_global_frame) const {
        geometry_msgs::TransformStamped transform_global_to_robot;
        if(!tf2_ros_helpers::lookupTransform(parameters_->robot_frame, parameters_->global_frame, ros::Time(),
                                             ros::Duration(parameters_->waitForTransform_timeout), *tf_buffer_,
                                             transform_global_to_robot)) {
            ROS_ERROR_STREAM("Can't get robot pose.");
            return false;
        }
        robot_pose_in_global_frame =
                tf2_helpers::getPoseOfTargetFrameInSourceFrame(transform_global_to_robot);

        return true;
    };

    bool getGoalInGlobalFrame(geometry_msgs::PoseStamped& goal_pose_in_global_frame) {
        geometry_msgs::TransformStamped transform_plan_to_global;
        if (!lookupTransformPlanToGlobal(transform_plan_to_global)) {
            ROS_ERROR_STREAM("Can't get goal in global frame.");
            return false;
        }

        local_planner_util_->getGoalInGlobalFrame(transform_plan_to_global, goal_pose_in_global_frame);

        return true;
    }

    bool getLocalPlan(const geometry_msgs::PoseStamped& robot_pose_in_global_frame,
                      std::vector<geometry_msgs::PoseStamped>& plan_in_global_frame) {
        geometry_msgs::TransformStamped transform_plan_to_global;
        if (!lookupTransformPlanToGlobal(transform_plan_to_global)) {
            ROS_ERROR_STREAM("Can't get local plan in global frame.");
            return false;
        }

        local_planner_util_->getLocalPlan(transform_plan_to_global, robot_pose_in_global_frame, plan_in_global_frame);

        return true;
    }

    bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
        return local_planner_util_->setPlan(orig_global_plan);
    }

    /**
     * @brief  Returns the global frame of the costmap
     * @return The global frame of the costmap
    */
    std::string getGlobalFrameID() { return parameters_->global_frame; }

    /**
     * @brief  Returns the local frame of the costmap
     * @return The local frame of the costmap
     */
    std::string getBaseFrameID() { return parameters_->robot_frame; }

    void setCostMap(const costmap_2d::Costmap2D& costmap) { local_planner_util_->setCostMap(costmap); }

    std::shared_ptr<const costmap_2d::Costmap2D> getCostmap() { return local_planner_util_->getCostmap(); }

    TrajectoryGeneratorConfig getTrajectoryGenerationConfig() { return local_planner_util_->getTrajectoryGenerationConfig(); }

    /**
    * @brief  Callback to update the local planner's parameters
    */
    void reconfigureRequest(const LocalPlannerUtilROSConfig& config) {
        // the parameters for LocalPlannerUtil are set by the reconfigure request through DWAPlanner
        boost::mutex::scoped_lock l(parameters_mutex_);
        parameters_->fromConfig(config);
    }

    std::string getGlobalFrame(){
        boost::mutex::scoped_lock l(parameters_mutex_);
        return parameters_->global_frame;
    }

    Eigen::Vector3f getAccLimits() { return local_planner_util_->getAccLimits(); }

    bool isGoalReached(double& current_distance_to_goal) {
        if (!initialized_) {
            ROS_ERROR("This planner has not been initialized, please call initialize() before using this planner");
            current_distance_to_goal = -1;
            return false;
        }

        geometry_msgs::PoseStamped robot_pose;
        if (!getRobotPoseInGlobalFrame(robot_pose)) {
            ROS_ERROR("Could not get robot pose");
            current_distance_to_goal = -1;
            return false;
        }

        geometry_msgs::PoseStamped goal_pose;
        if (!getGoalInGlobalFrame(goal_pose)) {
            ROS_ERROR("Could not get goal pose");
            current_distance_to_goal = -1;
            return false;
        }

        current_distance_to_goal = getGoalPositionDistance(robot_pose, goal_pose.pose.position.x, goal_pose.pose.position.y);
        if (current_distance_to_goal <= parameters_->xy_goal_tolerance) {
            ROS_INFO("Position reached");
            return true;
        } else {
            return false;
        }
    }

    private:
    bool lookupTransformPlanToGlobal(geometry_msgs::TransformStamped& transform_plan_to_global) {
        std::string plan_frame;
        if (!local_planner_util_->getPlanFrame(plan_frame)) { return false; }

        {
            boost::mutex::scoped_lock l(parameters_mutex_);
            if (!tf2_ros_helpers::lookupTransform(parameters_->global_frame, plan_frame, ros::Time(),
                                                  ros::Duration(parameters_->waitForTransform_timeout), *tf_buffer_,
                                                  transform_plan_to_global)) { return false; };
        }

        return true;
    }

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    mutable boost::mutex parameters_mutex_;
    std::shared_ptr<LocalPlannerUtilROSParameters> parameters_;
    std::shared_ptr<LocalPlannerUtil> local_planner_util_;
    bool initialized_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning

#endif /* ABSTRACT_LOCAL_PLANNER_ODOM_H_ */
