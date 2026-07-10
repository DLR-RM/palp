/*
 * LatchedStopRotateControllerROS.h
 *
 *  Created on: Apr 16, 2012
 *      Author: tkruse
 */

#pragma once

#include <memory>
#include <string>

#include <Eigen/Core>

#include <palp_trajectory_planning/trajectory_planner/ros/LocalPlannerUtilROS.h>
#include <palp_trajectory_planning/trajectory_planner/ros/OdometryHelperROS.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

class LatchedStopRotateControllerROS {
public:
  using ObstacleCheckFunction = boost::function<bool (Eigen::Vector3f pos,
                                                      Eigen::Vector3f vel,
                                                      Eigen::Vector3f vel_samples)>;

  LatchedStopRotateControllerROS(ros::NodeHandle node_handle,
                                 std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros,
                                 std::shared_ptr<OdometryHelperROS> odometry_helper_ros) :
    local_planner_util_ros_(local_planner_util_ros),
    odometry_helper_ros_(odometry_helper_ros),
    parameters_(std::make_shared<LatchedStopRotateControllerParameters>(node_handle)),
    xy_tolerance_latch_(false),
    rotating_to_goal_(false) {}

  ~LatchedStopRotateControllerROS() = default;

  void reconfigureRequest(const LatchedStopRotateControllerConfig& config);

  bool isPositionReached(const geometry_msgs::PoseStamped& global_pose);

  bool isGoalReached(const geometry_msgs::PoseStamped& global_pose);

  void resetLatching() {
    xy_tolerance_latch_ = false;
  }

  /**
   * @brief Stop the robot taking into account acceleration limits
   * @param  global_pose The pose of the robot in the global frame
   * @param  robot_vel The velocity of the robot
   * @param  cmd_vel The velocity commands to be filled
   * @return  True if a valid trajectory was found, false otherwise
   */
  bool stopWithAccLimits(const geometry_msgs::PoseStamped& global_pose,
                         const geometry_msgs::PoseStamped& robot_vel,
                         geometry_msgs::Twist& cmd_vel,
                         Eigen::Vector3f acc_lim,
                         double sim_period,
                         ObstacleCheckFunction obstacle_check_function);

  /**
   * @brief Once a goal position is reached... rotate to the goal orientation
   * @param  global_pose The pose of the robot in the global frame
   * @param  robot_vel The velocity of the robot
   * @param  goal_th The desired th value for the goal
   * @param  cmd_vel The velocity commands to be filled
   * @return  True if a valid trajectory was found, false otherwise
   */
  bool rotateToGoal(const geometry_msgs::PoseStamped& global_pose,
                    const geometry_msgs::PoseStamped& robot_vel,
                    double goal_th,
                    geometry_msgs::Twist& cmd_vel,
                    Eigen::Vector3f acc_lim,
                    double sim_period,
                    const TrajectoryGeneratorConfig& config,
                    ObstacleCheckFunction obstacle_check_function);

  bool computeVelocityCommandsStopRotate(geometry_msgs::Twist& cmd_vel,
                                         Eigen::Vector3f acc_lim,
                                         double sim_period,
                                         const geometry_msgs::PoseStamped& global_pose,
                                         ObstacleCheckFunction obstacle_check_function);

private:
  inline double sign(double x){
    return x < 0.0 ? -1.0 : 1.0;
  }

  std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros_;
  std::shared_ptr<OdometryHelperROS> odometry_helper_ros_;

  std::shared_ptr<LatchedStopRotateControllerParameters> parameters_;
  mutable  boost::mutex parameters_mutex_;

    // state weather we reached the goal area
  bool xy_tolerance_latch_;
  // state when we reached goal area and rotate towards goal orientation
  bool rotating_to_goal_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
