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

#include <memory>
#include <vector>

#include <Eigen/Core>

#include <nav_msgs/Path.h>

#include <palp_trajectory_planning/costmap_2d/Costmap2D.h>

#include <palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h>
#include <palp_trajectory_planning/trajectory_planner/ros/LocalPlannerUtilROS.h>
#include <palp_trajectory_planning/trajectory_planner/ros/MapGridVisualizerROS.h>
#include <palp_trajectory_planning/trajectory_planner/map_grid_cost_function.h>
#include <palp_trajectory_planning/trajectory_planner/obstacle_cost_function.h>
#include <palp_trajectory_planning/trajectory_planner/oscillation_cost_function.h>
#include <palp_trajectory_planning/trajectory_planner/simple_scored_sampling_planner.h>
#include <palp_trajectory_planning/trajectory_planner/simple_trajectory_generator.h>
#include <palp_trajectory_planning/trajectory_planner/trajectory.h>
#include <palp_trajectory_planning/trajectory_planner/twirling_cost_function.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
* @class DWAPlanner
* @brief A class implementing a local planner using the Dynamic Window Approach
*/
class DWAPlanner {
public:
  /**
   * @brief Constructor for the planner
   * @param planner_util
   */
  DWAPlanner(std::shared_ptr<LocalPlannerUtil> planner_util);

  /**
   * @brief Reconfigures the trajectory planner
   */
  void reconfigureRequest(const DWAPlannerConfig &config);

  /**
   * @brief  Check if a trajectory is legal for a position/velocity pair
   * @param pos The robot's position
   * @param vel The robot's velocity
   * @param vel_samples The desired velocity
   * @return True if the trajectory is valid, false otherwise
   */
  bool checkTrajectory(
      const Eigen::Vector3f pos,
      const Eigen::Vector3f vel,
      const Eigen::Vector3f vel_samples);

  /**
   * @brief Given the current position and velocity of the robot, find the best trajectory to exectue
   * @param global_pose The current position of the robot
   * @param global_vel The current velocity of the robot
   * @param drive_velocities The velocities to send to the robot base
   * @param all_explored pass NULL or a container to collect all trajectories for debugging (has a penalty)
   * @return The highest scoring trajectory. A cost >= 0 means the trajectory is legal to execute.
   */
  Trajectory findBestPath(
      const geometry_msgs::PoseStamped& global_pose,
      const geometry_msgs::PoseStamped& global_vel,
      geometry_msgs::PoseStamped& drive_velocities,
      std::shared_ptr<std::vector<Trajectory>> all_explored = nullptr);

  /**
   * @brief  Update the cost functions before planning
   * @param  global_pose The robot's current pose
   * @param  new_plan The new global plan
   * @param  footprint_spec The robot's footprint
   *
   * The obstacle cost function gets the footprint.
   * The path and goal cost functions get the global_plan
   * The alignment cost functions get a version of the global plan
   *   that is modified based on the global_pose
   */
  void updatePlanAndLocalCosts(const geometry_msgs::PoseStamped& global_pose,
      const std::vector<geometry_msgs::PoseStamped>& new_plan,
      const std::vector<geometry_msgs::Point>& footprint_spec);

  /**
   * @brief Get the period at which the local planner is expected to run
   * @return The simulation period
   */
  double getSimPeriod() const { return 1 / trajectory_generation_frequency_; }

  /**
   * @brief Compute the components and total cost for a map grid cell
   * @param cx The x coordinate of the cell in the map grid
   * @param cy The y coordinate of the cell in the map grid
   * @param path_cost Will be set to the path distance component of the cost function
   * @param goal_cost Will be set to the goal distance component of the cost function
   * @param occ_cost Will be set to the costmap value of the cell
   * @param total_cost Will be set to the value of the overall cost function, taking into account the scaling parameters
   * @return True if the cell is traversible and therefore a legal location for the robot to setPosition to
   */
  bool getCellCosts(int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost);

  /**
   * @brief Set the plan for a new goal that the local planner is following. This will reset all internal states.
   * @param orig_global_plan The plan to pass to the controller
   * @return True if the plan was updated successfully, false otherwise
   */
  bool setPlanForNewGoal(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

  /**
   * @brief Update the plan for the current goal that the local planner is following. This will only conditionally
   * reset internal states.
   * @param orig_global_plan The updated  plan to pass to the local planner
   * @return True if the plan was updated successfully, false otherwise
   */
  bool updatePlanForCurrentGoal(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);


private:
    std::vector<geometry_msgs::PoseStamped> global_plan_;

    Eigen::Vector3i vsamples_;
    double forward_point_distance_;
    double trajectory_generation_frequency_;///< @brief The number of seconds to use to compute max/min vels for dwa
    double cheat_factor_;

    std::shared_ptr<LocalPlannerUtil> planner_util_;

  // see constructor body for explanations
  SimpleTrajectoryGenerator generator_;

  OscillationCostFunction oscillation_costs_;
  ObstacleCostFunction obstacle_costs_;
  MapGridCostFunction path_costs_;
  MapGridCostFunction goal_costs_;
  MapGridCostFunction goal_front_costs_;
  MapGridCostFunction alignment_costs_;
  TwirlingCostFunction twirling_costs_;

  SimpleScoredSamplingPlanner scored_sampling_planner_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
