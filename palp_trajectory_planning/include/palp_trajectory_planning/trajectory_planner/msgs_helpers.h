//
// Created by fisc_m7 on 10/18/22.
//

#ifndef PALP_TRAJECTORY_PLANNING_MSGS_HELPERS_H
#define PALP_TRAJECTORY_PLANNING_MSGS_HELPERS_H

// tf2
#include "tf/transform_datatypes.h"

// ROS
#include "trajectory_msgs/JointTrajectoryPoint.h"
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Twist.h"

// RMC
#include "rmc_control_msgs/PantiltCmd.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

inline geometry_msgs::Pose getZeroPose() {
    geometry_msgs::Pose zeros;
    zeros.position.x = 0.0;
    zeros.position.y = 0.0;
    zeros.position.z = 0.0;
    zeros.orientation.x = 0.0;
    zeros.orientation.y = 0.0;
    zeros.orientation.z = 0.0;
    zeros.orientation.w = 1.0;

    return zeros;
}

inline geometry_msgs::Pose getGroundBasedRobotPose(const float& pos_x,
                                                   const float& pos_y,
                                                   const float& yaw) {
    geometry_msgs::Pose ground_based_robot_pose;
    ground_based_robot_pose.position.x = pos_x;
    ground_based_robot_pose.position.y = pos_y;
    ground_based_robot_pose.position.z = 0.0;
    ground_based_robot_pose.orientation = tf::createQuaternionMsgFromYaw(yaw);

    return ground_based_robot_pose;
}

inline geometry_msgs::Twist getZeroTwist() {
    geometry_msgs::Twist zeros;
    zeros.linear.x = 0.;
    zeros.linear.y = 0.;
    zeros.linear.z = 0.;
    zeros.angular.x = 0.;
    zeros.angular.y = 0.;
    zeros.angular.z = 0.;

    return zeros;
}

inline geometry_msgs::Twist getGroundBasedRobotTwist(const float& vel_linear_x,
                                                     const float& vel_linear_y,
                                                     const float& vel_angular_z) {
    geometry_msgs::Twist ground_based_robot_twist;
    ground_based_robot_twist.linear.x = vel_linear_x;
    ground_based_robot_twist.linear.y = vel_linear_y;
    ground_based_robot_twist.linear.z = 0.;
    ground_based_robot_twist.angular.x = 0.;
    ground_based_robot_twist.angular.y = 0.;
    ground_based_robot_twist.angular.z = vel_angular_z;

    return ground_based_robot_twist;
}

inline geometry_msgs::Twist getInPlaceRotationTwist(const float& vel_angular_z) {
    return getGroundBasedRobotTwist(0.0, 0.0, vel_angular_z);
}

inline geometry_msgs::Twist getCarlikeTwist(const float& vel_linear_x, const float& vel_angular_z) {
    return getGroundBasedRobotTwist(vel_linear_x, 0.0, vel_angular_z);
}

inline rmc_control_msgs::PantiltCmd getPanTiltVelocityCommand(const float& pan_velocity, const float& tilt_velocity) {
    rmc_control_msgs::PantiltCmd velocity_command;
    velocity_command.pan = pan_velocity;
    velocity_command.tilt = tilt_velocity;
    velocity_command.set_null = false;
    velocity_command.cmd_angle = false;

    return velocity_command;
}

inline rmc_control_msgs::PantiltCmd getPanTiltPositionCommand(const float& pan_angle, const float& tilt_angle) {
    rmc_control_msgs::PantiltCmd position_command;
    position_command.pan = pan_angle;
    position_command.tilt = tilt_angle;
    position_command.set_null = false;
    position_command.cmd_angle = true;

    return position_command;
}

inline rmc_control_msgs::PantiltCmd getZeroPanTiltVelocityCommand() {
    return getPanTiltVelocityCommand(0.0, 0.0);
}

inline double calculateLinearNorm(const geometry_msgs::Twist& twist) {
    return std::sqrt(twist.linear.x * twist.linear.x +
                     twist.linear.y * twist.linear.y +
                     twist.linear.z * twist.linear.z);
}

inline double calculateAngularNorm(const geometry_msgs::Twist& twist) {
    return std::sqrt(twist.angular.x * twist.angular.x +
                     twist.angular.y * twist.angular.y +
                     twist.angular.z * twist.angular.z);
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning

#endif //PALP_TRAJECTORY_PLANNING_MSGS_HELPERS_H
