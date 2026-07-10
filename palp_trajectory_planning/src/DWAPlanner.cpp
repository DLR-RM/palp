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

#include <palp_trajectory_planning/trajectory_planner/DWAPlanner.h>

#include <cmath>
#include <queue>

#include <tf/transform_datatypes.h>

#include <palp_trajectory_planning/costmap_2d/cost_values.h>

#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

void DWAPlanner::reconfigureRequest(const DWAPlannerConfig& config)
{
trajectory_generation_frequency_ = config.trajectory_generation_frequency;

TrajectoryGeneratorConfig trajectory_generator_config;
populateTrajectoryGeneratorConfig(config, trajectory_generator_config);
planner_util_->reconfigureRequest(trajectory_generator_config, config.prune_plan);

generator_.setParameters(
        config.sim_time,
        config.sim_granularity,
        config.angular_sim_granularity,
        config.continued_acceleration,
        getSimPeriod());

const double resolution = planner_util_->getCostmap()->getResolution();

path_costs_.setScale(resolution * config.path_distance_bias);

const double goal_distance_bias = resolution * config.goal_distance_bias;
goal_costs_.setScale(goal_distance_bias);
goal_costs_.setGoalProgressParameters(config.goal_progress_distance_critic / resolution, config.goal_progress_k);

// set forward_point_distance to zero to discard alignment
goal_front_costs_.setScale(resolution * config.goal_front_distance_bias);
cheat_factor_ = config.cheat_factor;
forward_point_distance_ = config.forward_point_distance;
goal_front_costs_.setXShift(config.forward_point_distance);
alignment_costs_.setScale(resolution * config.alignment_bias);
alignment_costs_.setXShift(config.forward_point_distance);

obstacle_costs_.setScale(config.obstacle_distance_bias);
obstacle_costs_.setSumScores(config.sum_scores);
// obstacle costs can vary due to scaling footprint feature
obstacle_costs_.setParams(config.max_vel_trans,
                          config.max_scaling_factor,
                          config.scaling_speed,
                          config.obstacle_distance_k,
                          config.obstacle_barrier_distance / resolution);

oscillation_costs_.setScale(config.oscillation_bias);
oscillation_costs_.setOscillationResetDist(config.oscillation_reset_dist, config.oscillation_reset_angle);

twirling_costs_.setScale(config.twirling_bias);

vsamples_ = {config.vx_samples, config.vy_samples, config.vth_samples};
}

DWAPlanner::DWAPlanner(std::shared_ptr<LocalPlannerUtil> planner_util) :
        planner_util_(planner_util),
        obstacle_costs_(planner_util->getCostmap()),
        path_costs_(planner_util->getCostmap(), MapGridCostFunction::MapGridCostFunctionType::kPathCost),
        goal_costs_(planner_util->getCostmap(), MapGridCostFunction::MapGridCostFunctionType::kGoalCost,
                    0.0, 0.0, true),
        goal_front_costs_(planner_util->getCostmap(), MapGridCostFunction::MapGridCostFunctionType::kGoalFrontCost,
                    0.0, 0.0, true),
        alignment_costs_(planner_util->getCostmap(), MapGridCostFunction::MapGridCostFunctionType::kAlignmentCost),
        cheat_factor_(1.0)
{
    //TODO setPosition these calls into their respective constructor
    oscillation_costs_.resetOscillationFlags();
    obstacle_costs_.setSumScores(false);
    goal_front_costs_.setStopOnFailure( false );
    alignment_costs_.setStopOnFailure( false );

// set up all the cost functions that will be applied in order
// (any function returning negative values will abort scoring, so the order can improve performance)
std::vector<TrajectoryCostFunction*> critics;
critics.push_back(&obstacle_costs_); // discards trajectories that setPosition into obstacles
critics.push_back(&oscillation_costs_); // discards oscillating motions (assisgns cost -1)
critics.push_back(&goal_front_costs_); // prefers trajectories that make the nose go towards (local) nose goal
critics.push_back(&alignment_costs_); // prefers trajectories that keep the robot nose on nose path
critics.push_back(&path_costs_); // prefers trajectories on global path
critics.push_back(&goal_costs_); // prefers trajectories that go towards (local) goal, based on wave propagation
critics.push_back(&twirling_costs_); // optionally prefer trajectories that don't spin

// trajectory generators
std::vector<TrajectorySampleGenerator*> generator_list;
generator_list.push_back(&generator_);

scored_sampling_planner_ = SimpleScoredSamplingPlanner(generator_list, critics);
}

// used for visualization only, total_costs are not really total costs
bool DWAPlanner::getCellCosts(int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost) {

path_cost = path_costs_.getCellCosts(cx, cy);
goal_cost = goal_costs_.getCellCosts(cx, cy);
if (path_cost == path_costs_.obstacleCosts() ||
    path_cost == path_costs_.unreachableCellCosts()) {
  return false;
}

obstacle_costs_.getCost(cx, cy, occ_cost);

total_cost =
    path_costs_.getScale() * path_cost +
    goal_costs_.getScale() * goal_cost +
    obstacle_costs_.getScale() * occ_cost;
return true;
}

bool DWAPlanner::setPlanForNewGoal(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
oscillation_costs_.resetOscillationFlags();
return planner_util_->setPlan(orig_global_plan);
}

bool DWAPlanner::updatePlanForCurrentGoal(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
  // Not resetting the oscillation flags could be a bit risky. If the updated path points into the direction
  // we are comping from, we might be impaired of moving.
  return planner_util_->setPlan(orig_global_plan);
}

/**
* This function is used when other strategies are to be applied,
* but the cost functions for obstacles are to be reused.
*/
bool DWAPlanner::checkTrajectory(
  Eigen::Vector3f pos,
  Eigen::Vector3f vel,
  Eigen::Vector3f vel_samples){
oscillation_costs_.resetOscillationFlags();
Trajectory traj;
geometry_msgs::PoseStamped goal_pose = global_plan_.back();
Eigen::Vector3f goal(goal_pose.pose.position.x, goal_pose.pose.position.y, tf::getYaw(goal_pose.pose.orientation));
generator_.initialise(pos, vel, goal, planner_util_->getTrajectoryGenerationConfig(),vsamples_, true);
generator_.generateTrajectory(pos, vel, vel_samples, traj);
double cost = scored_sampling_planner_.scoreTrajectory(traj, -1);
//if the trajectory is a legal one... the check passes
if(cost >= 0) {
  return true;
}
ROS_WARN("Invalid Trajectory %f, %f, %f, cost: %f", vel_samples[0], vel_samples[1], vel_samples[2], cost);

//otherwise the check fails
return false;
}

void DWAPlanner::updatePlanAndLocalCosts(
  const geometry_msgs::PoseStamped& global_pose,
  const std::vector<geometry_msgs::PoseStamped>& new_plan,
  const std::vector<geometry_msgs::Point>& footprint_spec) {
ROS_ERROR_STREAM_COND(new_plan.empty(), "New plan is empty." <<
    "Most likely, the most recent plan does not start at the current robot pose.");
global_plan_.resize(new_plan.size());
for (unsigned int i = 0; i < new_plan.size(); ++i) {
  global_plan_[i] = new_plan[i];
}

obstacle_costs_.setFootprint(footprint_spec);

// costs for going away from path
path_costs_.setTargetPoses(global_plan_);

// costs for not going towards the local goal as much as possible
goal_costs_.setTargetPoses(global_plan_);

// alignment costs
geometry_msgs::PoseStamped goal_pose = global_plan_.back();

Eigen::Vector3f pos(global_pose.pose.position.x, global_pose.pose.position.y, tf::getYaw(global_pose.pose.orientation));
double sq_dist =
    (pos[0] - goal_pose.pose.position.x) * (pos[0] - goal_pose.pose.position.x) +
    (pos[1] - goal_pose.pose.position.y) * (pos[1] - goal_pose.pose.position.y);

// we want the robot nose to be drawn to its final position
// (before robot turns towards goal orientation), not the end of the
// path for the robot center. Choosing the final position after
// turning towards goal orientation causes instability when the
// robot needs to make a 180 degree turn at the end
std::vector<geometry_msgs::PoseStamped> front_global_plan = global_plan_;
double angle_to_goal = atan2(goal_pose.pose.position.y - pos[1], goal_pose.pose.position.x - pos[0]);
front_global_plan.back().pose.position.x = front_global_plan.back().pose.position.x +
  forward_point_distance_ * cos(angle_to_goal);
front_global_plan.back().pose.position.y = front_global_plan.back().pose.position.y + forward_point_distance_ *
  sin(angle_to_goal);

goal_front_costs_.setTargetPoses(front_global_plan);

// keeping the nose on the path
if (sq_dist > forward_point_distance_ * forward_point_distance_ * cheat_factor_) {
  // costs for robot being aligned with path (nose on path, not ju
  alignment_costs_.setTargetPoses(global_plan_);
} else {
  // once we are close to goal, trying to keep the nose close to anything destabilizes behavior.
  alignment_costs_.setScale(0.0);
}
}


/*
* given the current state of the robot, find a good trajectory
*/
Trajectory DWAPlanner::findBestPath(
  const geometry_msgs::PoseStamped& global_pose,
  const geometry_msgs::PoseStamped& global_vel,
  geometry_msgs::PoseStamped& drive_velocities,
  std::shared_ptr<std::vector<Trajectory>> all_explored) {

Eigen::Vector3f pos(global_pose.pose.position.x, global_pose.pose.position.y, tf::getYaw(global_pose.pose.orientation));
Eigen::Vector3f vel(global_vel.pose.position.x, global_vel.pose.position.y, tf::getYaw(global_vel.pose.orientation));
geometry_msgs::PoseStamped goal_pose = global_plan_.back();
Eigen::Vector3f goal(goal_pose.pose.position.x, goal_pose.pose.position.y, tf::getYaw(goal_pose.pose.orientation));

// prepare cost functions and generators for this run
generator_.initialise(pos, vel, goal, planner_util_->getTrajectoryGenerationConfig(), vsamples_, true);

Trajectory best_trajectory;
best_trajectory.cost_ = -7;

// find best trajectory by sampling and scoring the samples
scored_sampling_planner_.findBestTrajectory(best_trajectory, all_explored);

// debrief stateful scoring functions
oscillation_costs_.updateOscillationFlags(pos, &best_trajectory, planner_util_->getTrajectoryGenerationConfig().min_vel_trans);

//if we don't have a legal trajectory, we'll just command zero
if (best_trajectory.cost_ < 0) {
  drive_velocities.pose.position.x = 0;
  drive_velocities.pose.position.y = 0;
  drive_velocities.pose.position.z = 0;
  drive_velocities.pose.orientation.w = 1;
  drive_velocities.pose.orientation.x = 0;
  drive_velocities.pose.orientation.y = 0;
  drive_velocities.pose.orientation.z = 0;
} else {
  drive_velocities.pose.position.x = best_trajectory.xv_;
  drive_velocities.pose.position.y = best_trajectory.yv_;
  drive_velocities.pose.position.z = 0;
  tf::Quaternion q;
  q.setRPY(0, 0, best_trajectory.thetav_);
  tf::quaternionTFToMsg(q, drive_velocities.pose.orientation);
}

return best_trajectory;
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
