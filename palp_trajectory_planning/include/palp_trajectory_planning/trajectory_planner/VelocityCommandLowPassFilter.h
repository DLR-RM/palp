//
// Created by fisc_m7 on 7/10/23.
//

#pragma once

// ros
#include "geometry_msgs/Twist.h"

// RMC
#include "rmc_control_msgs/PantiltCmd.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class BodyVelocityCommandLowPassFilter {
public:
    BodyVelocityCommandLowPassFilter() : k_alpha(1.0), previous_velocity_command_(getZeroTwist()) {};

    geometry_msgs::Twist filter(const geometry_msgs::Twist& new_velocity_command) {
        float vel_linear_x_dampened = k_alpha * new_velocity_command.linear.x +
                                      (1.0 - k_alpha) * previous_velocity_command_.linear.x;
        float vel_linear_y_dampened = k_alpha * new_velocity_command.linear.y +
                                      (1.0 - k_alpha) * previous_velocity_command_.linear.y;
        float vel_angular_z_dampened = k_alpha * new_velocity_command.angular.z +
                                       (1.0 - k_alpha) * previous_velocity_command_.angular.z;

        previous_velocity_command_ = getGroundBasedRobotTwist(vel_linear_x_dampened,
                                                              vel_linear_y_dampened,
                                                              vel_angular_z_dampened);

        return previous_velocity_command_;
    };

    void resetFilter() { previous_velocity_command_ = getZeroTwist(); }

    double k_alpha;

private:
    geometry_msgs::Twist previous_velocity_command_;
};

class PanTiltVelocityCommandLowPassFilter {
public:
    PanTiltVelocityCommandLowPassFilter() : k_alpha(1.0), previous_velocity_command_(getZeroPanTiltVelocityCommand()) {}

    rmc_control_msgs::PantiltCmd filter(const rmc_control_msgs::PantiltCmd& new_velocity_command) {
        float vel_pan_dampened = k_alpha * new_velocity_command.pan +
                                      (1.0 - k_alpha) * previous_velocity_command_.pan;
        float vel_tilt_dampened = k_alpha * new_velocity_command.tilt +
                                      (1.0 - k_alpha) * previous_velocity_command_.tilt;

        previous_velocity_command_ = getPanTiltPositionCommand(vel_pan_dampened, vel_tilt_dampened);

        return previous_velocity_command_;
    }

    void resetFilter() {
        previous_velocity_command_ = getZeroPanTiltVelocityCommand();
    }

    float k_alpha;

private:
    rmc_control_msgs::PantiltCmd previous_velocity_command_;
};


class FullBodyVelocityCommandLowPassFilter {
public:
    FullBodyVelocityCommandLowPassFilter() = default;

    void filter(const Eigen::Vector3f& new_command_body_velocities,
                const Eigen::Vector2f& new_command_pan_tilt_velocities,
                geometry_msgs::Twist& dampened_body_velocities,
                rmc_control_msgs::PantiltCmd& dampened_pan_tilt_velocities) {

        dampened_body_velocities = body_filter_.filter(
                getGroundBasedRobotTwist(new_command_body_velocities.x(),
                                         new_command_body_velocities.y(),
                                         new_command_body_velocities.z()));

        // hack for experiment on LRU, since controller does not take velocity commands, we command the position
        dampened_pan_tilt_velocities =
                getPanTiltPositionCommand(new_command_pan_tilt_velocities.x(), new_command_pan_tilt_velocities.y());
    };

    void filter(const Eigen::Vector3f& new_command_body_velocities,
                const Eigen::Vector2f& new_command_pan_tilt_velocities,
                Eigen::Vector3f& dampened_body_velocities,
                Eigen::Vector2f& dampened_pan_tilt_velocities) {

        const geometry_msgs::Twist filtered_body_velocities = body_filter_.filter(
                getGroundBasedRobotTwist(new_command_body_velocities.x(),
                                         new_command_body_velocities.y(),
                                         new_command_body_velocities.z()));

        dampened_body_velocities.x() = filtered_body_velocities.linear.x;
        dampened_body_velocities.y() = filtered_body_velocities.linear.y;
        dampened_body_velocities.z() = filtered_body_velocities.linear.z;

        const rmc_control_msgs::PantiltCmd filtered_pan_tilt_velocities = pan_tilt_filter.filter(
                getPanTiltVelocityCommand(new_command_pan_tilt_velocities.x(), new_command_pan_tilt_velocities.y()));

        dampened_pan_tilt_velocities.x() = filtered_pan_tilt_velocities.pan;
        dampened_pan_tilt_velocities.y() = filtered_pan_tilt_velocities.tilt;
    };

    void resetFilter() {
        body_filter_.resetFilter();
        pan_tilt_filter.resetFilter();
    }

    void setLowPassConstant(const double& k_alpha) {
        body_filter_.k_alpha = k_alpha;
        pan_tilt_filter.k_alpha = k_alpha;
    }

private:
    BodyVelocityCommandLowPassFilter body_filter_;
    PanTiltVelocityCommandLowPassFilter pan_tilt_filter;
};



}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
