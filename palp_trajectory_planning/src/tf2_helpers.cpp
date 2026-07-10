#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

// tf2
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

namespace tf2_helpers
{
    geometry_msgs::TransformStamped getInverseTransform(
            const geometry_msgs::TransformStamped& transform_source_frame_to_target_frame) {
        tf2::Stamped<tf2::Transform> transform_source_frame_to_target_frame_as_tf2_transform;
        tf2::fromMsg(transform_source_frame_to_target_frame,
                     transform_source_frame_to_target_frame_as_tf2_transform);

        tf2::Stamped<tf2::Transform> transform_target_frame_to_source_frame_as_tf2_transform;
        transform_target_frame_to_source_frame_as_tf2_transform.stamp_ =
                transform_source_frame_to_target_frame.header.stamp;
        transform_target_frame_to_source_frame_as_tf2_transform.frame_id_ =
                transform_source_frame_to_target_frame.child_frame_id;
        transform_target_frame_to_source_frame_as_tf2_transform.setData(
                transform_source_frame_to_target_frame_as_tf2_transform.inverse());

        geometry_msgs::TransformStamped transform_target_frame_to_source_frame =
                tf2::toMsg(transform_target_frame_to_source_frame_as_tf2_transform);
        transform_target_frame_to_source_frame.child_frame_id =
                transform_source_frame_to_target_frame.header.frame_id;

        return transform_target_frame_to_source_frame;
    }

    geometry_msgs::PoseStamped getPoseOfTargetFrameInSourceFrame(
            const geometry_msgs::TransformStamped& transform_source_frame_to_target_frame) {
        tf2::Stamped<tf2::Transform> pose_of_target_frame_in_source_frame_as_tf_transform;
        pose_of_target_frame_in_source_frame_as_tf_transform.stamp_ =
                transform_source_frame_to_target_frame.header.stamp;
        pose_of_target_frame_in_source_frame_as_tf_transform.frame_id_ =
                transform_source_frame_to_target_frame.header.frame_id;

        tf2::Stamped<tf2::Transform> transform_source_frame_to_target_frame_as_tf2_transform;
        tf2::fromMsg(transform_source_frame_to_target_frame,
                         transform_source_frame_to_target_frame_as_tf2_transform);
        pose_of_target_frame_in_source_frame_as_tf_transform.setData(
                transform_source_frame_to_target_frame_as_tf2_transform.inverse());

        geometry_msgs::PoseStamped pose_of_target_frame_in_source_frame;
        tf2::toMsg(pose_of_target_frame_in_source_frame_as_tf_transform,
                   pose_of_target_frame_in_source_frame);

        return pose_of_target_frame_in_source_frame;
    }

    geometry_msgs::TransformStamped getTransformSourceFrameToTargetFrame(
            const geometry_msgs::PoseStamped& pose_target_frame_in_source_frame, const std::string& target_frame) {
        geometry_msgs::TransformStamped transform_source_frame_to_target_frame;
        transform_source_frame_to_target_frame.header.frame_id = target_frame;
        transform_source_frame_to_target_frame.header.stamp = pose_target_frame_in_source_frame.header.stamp;
        transform_source_frame_to_target_frame.child_frame_id = pose_target_frame_in_source_frame.header.frame_id;

        tf2::Stamped<tf2::Transform> pose_target_frame_in_source_frame_as_tf_transform;
        tf2::fromMsg(pose_target_frame_in_source_frame, pose_target_frame_in_source_frame_as_tf_transform);
        transform_source_frame_to_target_frame.transform =
                tf2::toMsg(pose_target_frame_in_source_frame_as_tf_transform.inverse());

        return transform_source_frame_to_target_frame;
    }
} // namespace tf2_helpers
