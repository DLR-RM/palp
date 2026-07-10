#ifndef PALP_TRAJECTORY_PLANNING_TF2_HELPERS_H
#define PALP_TRAJECTORY_PLANNING_TF2_HELPERS_H

// ROS
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/TransformStamped.h"

namespace tf2_helpers
{
    /*!
     * @brief Returns the inverse, i.e. transform_target_frame_to_source_frame
     *
     * @param transform_source_frame_to_target_frame
     * @return
     */
    geometry_msgs::TransformStamped getInverseTransform(
            const geometry_msgs::TransformStamped& transform_source_frame_to_target_frame);

    /*!
     * @brief Returns the pose of target frame's origin in source frame.
     *
     * @param transform_source_frame_to_target_frame
     * @return
     */
    geometry_msgs::PoseStamped getPoseOfTargetFrameInSourceFrame(
            const geometry_msgs::TransformStamped& transform_source_frame_to_target_frame);

    /*!
     * @brief Returns the transform from source frame to target frame with origin at pose's origin
     *
     * @param pose_target_frame_in_source_frame
     * @return
     */
    geometry_msgs::TransformStamped getTransformSourceFrameToTargetFrame(
            const geometry_msgs::PoseStamped& pose_target_frame_in_source_frame, const std::string& target_frame);
} // namespace tf2_helpers

#endif
