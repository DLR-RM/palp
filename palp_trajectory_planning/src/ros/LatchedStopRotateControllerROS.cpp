/*
 * LatchedStopRotateControllerROS.cpp
 *
 *  Created on: Apr 16, 2012
 *      Author: tkruse
 */

#include <palp_trajectory_planning/trajectory_planner/ros/LatchedStopRotateControllerROS.h>

#include <cmath>

#include <Eigen/Core>

#include <angles/angles.h>
#include <nav_msgs/Odometry.h>

#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>

#include <tf/transform_datatypes.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

void LatchedStopRotateControllerROS::reconfigureRequest(const LatchedStopRotateControllerConfig& config) {
    boost::mutex::scoped_lock lock(parameters_mutex_);
    parameters_->fromConfig(config);
}

/**
 * returns true if we have passed the goal position.
 * Meaning we might have overshot on the position beyond tolerance, yet still return true.
 * Also goal orientation might not yet be true
 */
bool LatchedStopRotateControllerROS::isPositionReached(const geometry_msgs::PoseStamped& global_pose) {
  boost::mutex::scoped_lock lock(parameters_mutex_);

  double xy_goal_tolerance = parameters_->xy_goal_tolerance;

  //we assume the global goal is the last point in the global plan
  geometry_msgs::PoseStamped goal_pose;
  if ( !local_planner_util_ros_->getGoalInGlobalFrame(goal_pose)) {
    return false;
  }

  double goal_x = goal_pose.pose.position.x;
  double goal_y = goal_pose.pose.position.y;

  //check to see if we've reached the goal position
  if ((parameters_->latch_xy_goal_tolerance && xy_tolerance_latch_) ||
      getGoalPositionDistance(global_pose, goal_x, goal_y) <= xy_goal_tolerance) {
    xy_tolerance_latch_ = true;
    return true;
  }
  return false;
}


/**
 * returns true if we have passed the goal position and have reached goal orientation.
 * Meaning we might have overshot on the position beyond tolerance, yet still return true.
 */
bool LatchedStopRotateControllerROS::isGoalReached(const geometry_msgs::PoseStamped& global_pose) {
  boost::mutex::scoped_lock lock(parameters_mutex_);

  double xy_goal_tolerance = parameters_->xy_goal_tolerance;
  double theta_stopped_vel = parameters_->theta_stopped_vel;
  double trans_stopped_vel = parameters_->trans_stopped_vel;

  //copy over the odometry information
  nav_msgs::Odometry base_odom;
  odometry_helper_ros_->odometry_helper.getOdometry(base_odom);

  //we assume the global goal is the last point in the global plan
  geometry_msgs::PoseStamped goal_pose;
  if ( !local_planner_util_ros_->getGoalInGlobalFrame(goal_pose)) {
    return false;
  }

  double goal_x = goal_pose.pose.position.x;
  double goal_y = goal_pose.pose.position.y;

  //check to see if we've reached the goal position
  if ((parameters_->latch_xy_goal_tolerance && xy_tolerance_latch_) ||
      getGoalPositionDistance(global_pose, goal_x, goal_y) <= xy_goal_tolerance) {
    //if the user wants to latch goal tolerance, if we ever reach the goal location, we'll
    //just rotate in place
    if (parameters_->latch_xy_goal_tolerance && ! xy_tolerance_latch_) {
      ROS_DEBUG("Goal position reached (check), stopping and turning in place");
      xy_tolerance_latch_ = true;
    }
    double goal_th = tf::getYaw(goal_pose.pose.orientation);
    double angle = getGoalOrientationAngleDifference(global_pose, goal_th);
    //check to see if the goal orientation has been reached
    if (fabs(angle) <= parameters_->yaw_goal_tolerance) {
      //make sure that we're actually stopped before returning success
      if (stopped(base_odom, theta_stopped_vel, trans_stopped_vel)) {
        return true;
      }
    }
  }
  return false;
}

bool LatchedStopRotateControllerROS::stopWithAccLimits(const geometry_msgs::PoseStamped& global_pose,
                                                       const geometry_msgs::PoseStamped& robot_vel,
                                                       geometry_msgs::Twist& cmd_vel,
                                                       Eigen::Vector3f acc_lim,
                                                       double sim_period,
                                                       ObstacleCheckFunction obstacle_check_function) {

  //slow down with the maximum possible acceleration... we should really use the frequency that we're running at to determine what is feasible
  //but we'll use a tenth of a second to be consistent with the implementation of the local planner.
  double vx = sign(robot_vel.pose.position.x) * std::max(0.0, (fabs(robot_vel.pose.position.x) - acc_lim[0] * sim_period));
  double vy = sign(robot_vel.pose.position.y) * std::max(0.0, (fabs(robot_vel.pose.position.y) - acc_lim[1] * sim_period));

  double vel_yaw = tf::getYaw(robot_vel.pose.orientation);
  double vth = sign(vel_yaw) * std::max(0.0, (fabs(vel_yaw) - acc_lim[2] * sim_period));

  //we do want to check whether or not the command is valid
  double yaw = tf::getYaw(global_pose.pose.orientation);
  bool valid_cmd =
          obstacle_check_function(Eigen::Vector3f(global_pose.pose.position.x, global_pose.pose.position.y, yaw),
                               Eigen::Vector3f(robot_vel.pose.position.x, robot_vel.pose.position.y, vel_yaw),
                               Eigen::Vector3f(vx, vy, vth));

  //if we have a valid command, we'll pass it on, otherwise we'll command all zeros
  if(valid_cmd){
    ROS_DEBUG_NAMED("latched_stop_rotate", "Slowing down... using vx, vy, vth: %.2f, %.2f, %.2f", vx, vy, vth);
    cmd_vel.linear.x = vx;
    cmd_vel.linear.y = vy;
    cmd_vel.angular.z = vth;
    return true;
  }
  ROS_WARN("Stopping cmd in collision");
  cmd_vel.linear.x = 0.0;
  cmd_vel.linear.y = 0.0;
  cmd_vel.angular.z = 0.0;
  return false;
}

bool LatchedStopRotateControllerROS::rotateToGoal(const geometry_msgs::PoseStamped& global_pose,
                                                  const geometry_msgs::PoseStamped& robot_vel,
                                                  double goal_th,
                                                  geometry_msgs::Twist& cmd_vel,
                                                  Eigen::Vector3f acc_lim,
                                                  double sim_period,
                                                  const TrajectoryGeneratorConfig& config,
                                                  ObstacleCheckFunction obstacle_check_function) {
  double yaw = tf::getYaw(global_pose.pose.orientation);
  double vel_yaw = tf::getYaw(robot_vel.pose.orientation);
  cmd_vel.linear.x = 0;
  cmd_vel.linear.y = 0;
  double ang_diff = angles::shortest_angular_distance(yaw, goal_th);

  double v_theta_samp = std::min(config.max_vel_theta, std::max(config.min_vel_theta, fabs(ang_diff)));

  //take the acceleration config of the robot into account
  double max_acc_vel = fabs(vel_yaw) + acc_lim[2] * sim_period;
  double min_acc_vel = fabs(vel_yaw) - acc_lim[2] * sim_period;

  v_theta_samp = std::min(std::max(fabs(v_theta_samp), min_acc_vel), max_acc_vel);

  //we also want to make sure to send a velocity that allows us to stop when we reach the goal given our acceleration config
  double max_speed_to_stop = sqrt(2 * acc_lim[2] * fabs(ang_diff));
  v_theta_samp = std::min(max_speed_to_stop, fabs(v_theta_samp));

  v_theta_samp = std::min(config.max_vel_theta, std::max(config.min_vel_theta, v_theta_samp));

  if (ang_diff < 0) {
    v_theta_samp = - v_theta_samp;
  }

  //we still want to lay down the footprint of the robot and check if the action is legal
  bool valid_cmd =
          obstacle_check_function(Eigen::Vector3f(global_pose.pose.position.x, global_pose.pose.position.y, yaw),
                               Eigen::Vector3f(robot_vel.pose.position.x, robot_vel.pose.position.y, vel_yaw),
                               Eigen::Vector3f( 0.0, 0.0, v_theta_samp));

  if (valid_cmd) {
    ROS_DEBUG_NAMED("dwa_local_planner", "Moving to desired goal orientation, th cmd: %.2f, valid_cmd: %d", v_theta_samp, valid_cmd);
    cmd_vel.angular.z = v_theta_samp;
    return true;
  }
  ROS_WARN("Rotation cmd in collision");
  cmd_vel.angular.z = 0.0;
  return false;

}

bool LatchedStopRotateControllerROS::computeVelocityCommandsStopRotate(geometry_msgs::Twist& cmd_vel,
                                                                       Eigen::Vector3f acc_lim,
                                                                       double sim_period,
                                                                       const geometry_msgs::PoseStamped& global_pose,
                                                                       ObstacleCheckFunction obstacle_check_function) {
  //we assume the global goal is the last point in the global plan
  geometry_msgs::PoseStamped goal_pose;
  if ( !local_planner_util_ros_->getGoalInGlobalFrame(goal_pose)) {
    ROS_ERROR("Could not get goal pose");
    return false;
  }

  boost::mutex::scoped_lock lock(parameters_mutex_);

  //if the user wants to latch goal tolerance, if we ever reach the goal location, we'll
  //just rotate in place
  if (parameters_->latch_xy_goal_tolerance && ! xy_tolerance_latch_ ) {
    ROS_INFO("Goal position reached, stopping and turning in place");
    xy_tolerance_latch_ = true;
  }
  //check to see if the goal orientation has been reached
  double goal_th = tf::getYaw(goal_pose.pose.orientation);
  double angle = getGoalOrientationAngleDifference(global_pose, goal_th);
  if (fabs(angle) <= parameters_->yaw_goal_tolerance) {
    //set the velocity command to zero
    cmd_vel.linear.x = 0.0;
    cmd_vel.linear.y = 0.0;
    cmd_vel.angular.z = 0.0;
    rotating_to_goal_ = false;
  } else {
    ROS_DEBUG("Angle: %f Tolerance: %f", angle, parameters_->yaw_goal_tolerance);
    geometry_msgs::PoseStamped robot_vel;
    odometry_helper_ros_->odometry_helper.getRobotVel(robot_vel);
    nav_msgs::Odometry base_odom;
    odometry_helper_ros_->odometry_helper.getOdometry(base_odom);

    //if we're not stopped yet... we want to stop... taking into account the acceleration limits of the robot
    if ( ! rotating_to_goal_ && !stopped(base_odom, parameters_->theta_stopped_vel, parameters_->trans_stopped_vel)) {
      if ( ! stopWithAccLimits(
          global_pose,
          robot_vel,
          cmd_vel,
          acc_lim,
          sim_period,
          obstacle_check_function)) {
        ROS_INFO("Error when stopping.");
        return false;
      }
      ROS_DEBUG("Stopping...");
    }
    //if we're stopped... then we want to rotate to goal
    else {
      //set this so that we know its OK to be moving
      rotating_to_goal_ = true;
      if ( ! rotateToGoal(
          global_pose,
          robot_vel,
          goal_th,
          cmd_vel,
          acc_lim,
          sim_period,
          local_planner_util_ros_->getTrajectoryGenerationConfig(),
          obstacle_check_function)) {
        ROS_INFO("Error when rotating.");
        return false;
      }
      ROS_DEBUG("Rotating...");
    }
  }

  return true;
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
