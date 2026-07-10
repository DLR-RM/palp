//
// Created by fisc_m7 on 6/5/23.
//

#pragma once

// OpenCV
#include "opencv/cv.h"

// tf2
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

// trajectory_planning
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @brief returns the transformation from local frame to tcp frame
 *
 * @param joint_trajectory_point_in_local_frame
 * @param transform_robot_frame_to_tcp_base_frame
 * @return returns the transformation from local frame to tcp frame
 */
inline tf2::Transform getTransformationLocalFrameToTCPFrame(
        const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
        const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) {
    //TODO we are agnostic to the stamped part of Transform -> either use it directly or work on unstamped types
    //thus either have all the trailing frame names or don't have them and make sure the frames are properly set
    geometry_msgs::PoseStamped robot_pose_in_local_frame;
    robot_pose_in_local_frame.pose =
            full_body_trajectory::getRobotPoseFromJointTrajectoryPoint(joint_trajectory_point_in_local_frame);
    geometry_msgs::TransformStamped transform_local_frame_to_robot_frame =
            tf2_helpers::getTransformSourceFrameToTargetFrame(robot_pose_in_local_frame, "");
    tf2::Transform transform_local_frame_to_robot_frame_as_tf2_transform;
    tf2::fromMsg(transform_local_frame_to_robot_frame.transform,
                 transform_local_frame_to_robot_frame_as_tf2_transform);

    tf2::Transform transform_robot_frame_to_tcp_base_frame_as_tf2_transform;
    tf2::fromMsg(transform_robot_frame_to_tcp_base_frame.transform,
                 transform_robot_frame_to_tcp_base_frame_as_tf2_transform);

    geometry_msgs::PoseStamped tcp_pose_in_tcp_base_frame;
    tcp_pose_in_tcp_base_frame.pose =
            full_body_trajectory::getTCPPoseInTCPBaseFrameFromJointTrajectoryPoint(
                    joint_trajectory_point_in_local_frame);
    geometry_msgs::TransformStamped transform_tcp_base_frame_to_tcp_frame =
            tf2_helpers::getTransformSourceFrameToTargetFrame(tcp_pose_in_tcp_base_frame, "");
    tf2::Transform transform_tcp_base_frame_to_tcp_frame_as_tf2_transform;
    tf2::fromMsg(transform_tcp_base_frame_to_tcp_frame.transform,
                 transform_tcp_base_frame_to_tcp_frame_as_tf2_transform);

    tf2::Transform transform_local_frame_to_tcp_frame_as_tf2_transform =
            transform_tcp_base_frame_to_tcp_frame_as_tf2_transform *
            transform_robot_frame_to_tcp_base_frame_as_tf2_transform *
            transform_local_frame_to_robot_frame_as_tf2_transform;

    return transform_local_frame_to_tcp_frame_as_tf2_transform;
}
/**
 * @brief returns the transformation from local frame to camera frame
 *
 * @param joint_trajectory_point_in_local_frame
 * @param transform_robot_frame_to_tcp_base_frame
 * @return returns the transformation from local frame to camera frame
 */
inline tf2::Transform getTransformationLocalFrameToCameraFrame(
        const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
        const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) {
    tf2::Transform transform_tcp_frame_to_camera_frame_as_tf2_transform;
    transform_tcp_frame_to_camera_frame_as_tf2_transform.setOrigin({0, 0, 0});
    transform_tcp_frame_to_camera_frame_as_tf2_transform.setBasis({0, -1, 0,
                                                                   0, 0, -1,
                                                                   1, 0, 0});

    tf2::Transform transform_local_frame_to_camera_frame_as_tf2_transform =
            transform_tcp_frame_to_camera_frame_as_tf2_transform *
                    getTransformationLocalFrameToTCPFrame(joint_trajectory_point_in_local_frame,
                                                          transform_robot_frame_to_tcp_base_frame);
    return transform_local_frame_to_camera_frame_as_tf2_transform;
}

/**
 * @brief returns the projective transformation from local frame to camera frame
 *
 * @param joint_trajectory_point_in_local_frame
 * @param transform_robot_frame_to_tcp_base_frame
 * @return returns the projective transformation from local frame to camera frame
 */
inline cv::Matx34d getProjectiveTransformationLocalFrameToCameraFrame(
        const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
        const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) {
    auto transform_local_frame_to_camera_frame_as_tf2_transform = getTransformationLocalFrameToCameraFrame(
            joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame);

    auto R = transform_local_frame_to_camera_frame_as_tf2_transform.getBasis();
    auto t = transform_local_frame_to_camera_frame_as_tf2_transform.getOrigin();

    cv::Matx34d Rt_local_frame_to_camera_frame_projective {R[0][0], R[0][1], R[0][2], t[0],
                                                           R[1][0], R[1][1], R[1][2], t[1],
                                                           R[2][0], R[2][1], R[2][2], t[2]};

    return Rt_local_frame_to_camera_frame_projective;
}

/**
 * @brief check visibility of feature
 *
 * we use the notation from https://docs.opencv.org/3.4.19/d9/d0c/group__calib3d.html
 *
 * @param feature_in_local_frame
 * @param Rt_projective_local_frame_to_camera_frame
 * @param camera_intrinsics
 * @param camera_width
 * @param camera_height
 * @param max_distance_for_co_visibility
 * @return returns true if feature is visible on the camera sensor and false otherwise
 */
inline bool checkVisibility(const cv::Matx41d feature_in_local_frame,
                     const cv::Matx34d& Rt_projective_local_frame_to_camera_frame,
                     const cv::Matx33d& camera_intrinsics,
                     const uint32_t& camera_width,
                     const uint32_t& camera_height,
                     const double& max_distance_for_co_visibility = std::numeric_limits<double>::infinity()) {
    const cv::Matx31d feature_in_camera_frame = Rt_projective_local_frame_to_camera_frame * feature_in_local_frame;
    if (feature_in_camera_frame(2) < 0.0 || norm(feature_in_camera_frame) > max_distance_for_co_visibility) {
        // feature is behind the camera or too far away
        return false;
    }

    const cv::Matx31d feature_in_pixel_frame_homogeneous = camera_intrinsics * feature_in_camera_frame;
    const cv::Matx21d feature_in_pixel_frame {
            feature_in_pixel_frame_homogeneous(0) / feature_in_pixel_frame_homogeneous(2),
            feature_in_pixel_frame_homogeneous(1) / feature_in_pixel_frame_homogeneous(2)};

    return (feature_in_pixel_frame(0) >= 0.0) &&
           (feature_in_pixel_frame(0) <= camera_width) &&
           (feature_in_pixel_frame(1) >= 0.0) &&
           (feature_in_pixel_frame(1) <= camera_height);
}

} // namespace palp_trajectory_planning
} // namespace trajectory_planning