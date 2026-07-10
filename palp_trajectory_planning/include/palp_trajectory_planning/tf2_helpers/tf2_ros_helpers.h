#ifndef PALP_TRAJECTORY_PLANNING_TF2_ROS_HELPERS_H
#define PALP_TRAJECTORY_PLANNING_TF2_ROS_HELPERS_H

// ROS
#include "geometry_msgs/TransformStamped.h"
#include "ros/ros.h"

// tf2
#include "tf2_ros/buffer.h"

namespace tf2_ros_helpers
{
    /*!
     * @brief Wraps tf2_ros::Buffer::lookUpTransform and catches exceptions.
     *
     * @param target_frame
     * @param source_frame
     * @param time
     * @param timeout
     * @param tf_buffer
     * @param transform_source_frame_to_target_frame
     * @return Returns true of lookUpTransform possible and false otherwise.
     */
    bool lookupTransform(const std::string& target_frame,
                         const std::string& source_frame,
                         const ros::Time& time,
                         const ros::Duration& timeout,
                         const tf2_ros::Buffer& tf_buffer,
                         geometry_msgs::TransformStamped& transform_source_frame_to_target_frame);
} // namespace tf2_helpers

#endif
