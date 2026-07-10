//
// Created by fisc_m7 on 1/10/23.
//

#include "palp_trajectory_planning/trajectory_planner/POIFullBodyTrajectoryCostFunction.h"

// std
#include <complex>

// ROS
#include "angles/angles.h"

// tf2
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

geometry_msgs::PoseStamped POIFullBodyTrajectoryCostFunction::getPOIInTCPBaseFrame(
        const geometry_msgs::PoseStamped& robot_pose_in_local_frame) const {
    geometry_msgs::TransformStamped transform_local_frame_to_robot_frame =
            tf2_helpers::getTransformSourceFrameToTargetFrame(robot_pose_in_local_frame,
                                                              transform_robot_frame_to_tcp_base_frame_.child_frame_id);

    geometry_msgs::PoseStamped POI_in_robot_frame;
    tf2::doTransform(poi_pose_in_local_frame_, POI_in_robot_frame, transform_local_frame_to_robot_frame);
    geometry_msgs::PoseStamped POI_in_tcp_base_frame;
    tf2::doTransform(POI_in_robot_frame, POI_in_tcp_base_frame, transform_robot_frame_to_tcp_base_frame_);

    return POI_in_tcp_base_frame;
}

void calculatePanTiltAnglesForLookingAtPose(
        const geometry_msgs::PoseStamped& pose_in_TCP_base_frame, double& pan_angle, double& tilt_angle) {
    double yaw_tcp_base_to_pose = atan2(pose_in_TCP_base_frame.pose.position.y,
                                        pose_in_TCP_base_frame.pose.position.x);
    pan_angle = angles::normalize_angle(yaw_tcp_base_to_pose);

    double distance_TCP_base_to_pose = Eigen::Vector2d(pose_in_TCP_base_frame.pose.position.x,
                                                       pose_in_TCP_base_frame.pose.position.y).norm();
    double tilt_tcp_base_to_pose = atan2(pose_in_TCP_base_frame.pose.position.z, distance_TCP_base_to_pose);
    tilt_angle = angles::normalize_angle(tilt_tcp_base_to_pose);
}

void getPanTiltAnglesAtEndOfTrajectoryInTCPFrame(const FullBodyTrajectory& traj,
                                                 double& pan_angle,
                                                 double& tilt_angle) {
    trajectory_msgs::JointTrajectoryPoint robot_at_end_of_trajectory_in_local_frame_as_trajectory_point;
    traj.getEndpoint(robot_at_end_of_trajectory_in_local_frame_as_trajectory_point);

    pan_angle = robot_at_end_of_trajectory_in_local_frame_as_trajectory_point.positions.at(3);
    tilt_angle = robot_at_end_of_trajectory_in_local_frame_as_trajectory_point.positions.at(4);
}

double POIFullBodyTrajectoryCostFunction::scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const {
    if (getScale() == 0) {
        return 0.0;
    }

    if (!isPOIValid()) {
        return 0.0;
    }
    
    geometry_msgs::PoseStamped robot_pose_at_end_of_trajectory_in_local_frame;
    full_body_trajectory.getRobotPoseAtEndOfTrajectory(robot_pose_at_end_of_trajectory_in_local_frame);

    geometry_msgs::PoseStamped POI_in_TCP_base_frame =
            getPOIInTCPBaseFrame(robot_pose_at_end_of_trajectory_in_local_frame);

    //TODO check if POI is outside config_.min_distance_to_tracked_pose

    double pan_angle_for_looking_at_pose;
    double tilt_angle_for_looking_at_pose;
    calculatePanTiltAnglesForLookingAtPose(POI_in_TCP_base_frame,
                                           pan_angle_for_looking_at_pose,
                                           tilt_angle_for_looking_at_pose);

    double pan_angle_at_end_of_trajectory;
    double tilt_angle_at_end_of_trajectory;
    getPanTiltAnglesAtEndOfTrajectoryInTCPFrame(full_body_trajectory,
                                                pan_angle_at_end_of_trajectory,
                                                tilt_angle_at_end_of_trajectory);

    const double scaled_cost = getScale() * std::abs(
            std::complex<double>(pan_angle_for_looking_at_pose - pan_angle_at_end_of_trajectory,
                                 tilt_angle_for_looking_at_pose - tilt_angle_at_end_of_trajectory));
    full_body_trajectory.addPerceptionCost(scaled_cost);

    return full_body_trajectory.repect_perception_cost_for_planning ? scaled_cost : 0.0;
}

template <typename T> int sgn(T val) {
    return (T(0) < val) - (val < T(0));
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning