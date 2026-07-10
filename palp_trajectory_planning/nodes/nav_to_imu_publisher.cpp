//
// Created by fisc_m7 on 2/15/24.
//

// ROS
#include "geometry_msgs/TransformStamped.h"
#include "ros/ros.h"

// tf2
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

// RMC
#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

int main(int argc, char **argv) {
    ros::init(argc, argv, "nav_to_imu_publisher");
    ros::NodeHandle private_node_handle("~");

    std::shared_ptr<tf2_ros::Buffer> tf_buffer = std::make_shared<tf2_ros::Buffer>(ros::Duration(10));
    tf2_ros::TransformListener tf_listener(*tf_buffer);
    // waiting for the buffer to fill ...
    ros::Rate(1.0).sleep();

    std::string nav_frame;
    private_node_handle.param<std::string>("nav_frame", nav_frame, "nav");
    std::string vo_0_frame;
    private_node_handle.param<std::string>("vo_0_frame", vo_0_frame, "vo_0");
    std::string imu_frame;
    private_node_handle.param<std::string>("imu_frame", imu_frame, "imu");
    std::string cam_frame;
    private_node_handle.param<std::string>("cam_frame", cam_frame, "camera_left");

    ros::Rate tf_publishing_rate(
            private_node_handle.param("tf_publishing_rate", 20.0));

    const ros::Duration wait_for_transform_timeout(
            private_node_handle.param("wait_for_transform_timeout", 0.05));

    geometry_msgs::TransformStamped transform_stamped_imu_frame_to_cam_frame;
    while (!tf2_ros_helpers::lookupTransform(cam_frame, imu_frame, ros::Time::now(),
                                             wait_for_transform_timeout, *tf_buffer,
                                             transform_stamped_imu_frame_to_cam_frame)) {}
    tf2::Transform transform_imu_frame_to_cam_frame;
    tf2::fromMsg(transform_stamped_imu_frame_to_cam_frame.transform, transform_imu_frame_to_cam_frame);

    // This line needs some explanation. The initial transform from cam to imu is the same as vo_0 to nav
    const tf2::Transform transform_vo_0_frame_to_nav_frame = transform_imu_frame_to_cam_frame.inverse();

    while (ros::ok()) {
        geometry_msgs::TransformStamped transform_stamped_cam_frame_to_vo_0_frame;
        if (!tf2_ros_helpers::lookupTransform(vo_0_frame, cam_frame,
                                              ros::Time(0), // the latest is good, we don't want to block here
                                              wait_for_transform_timeout, *tf_buffer,
                                              transform_stamped_cam_frame_to_vo_0_frame)) {
            ROS_WARN_STREAM("Skipping publishing of nav to imu frame!");

            continue;
        }
        tf2::Transform transform_cam_frame_to_vo_0_frame;
        tf2::fromMsg(transform_stamped_cam_frame_to_vo_0_frame.transform, transform_cam_frame_to_vo_0_frame);

        if (!tf2_ros_helpers::lookupTransform(cam_frame, imu_frame,
                                              ros::Time(0), // the latest is good, we don't want to block here
                                              wait_for_transform_timeout, *tf_buffer,
                                              transform_stamped_imu_frame_to_cam_frame)) {}
        tf2::fromMsg(transform_stamped_imu_frame_to_cam_frame.transform, transform_imu_frame_to_cam_frame);

        const tf2::Transform transform_imu_frame_to_nav_frame = transform_vo_0_frame_to_nav_frame *
                                                                transform_cam_frame_to_vo_0_frame *
                                                                transform_imu_frame_to_cam_frame;


        geometry_msgs::TransformStamped pose_of_imu_frame_in_nav_frame;
        pose_of_imu_frame_in_nav_frame.header.stamp = ros::Time::now();
        pose_of_imu_frame_in_nav_frame.header.frame_id = nav_frame;
        pose_of_imu_frame_in_nav_frame.child_frame_id = imu_frame;
        pose_of_imu_frame_in_nav_frame.transform = tf2::toMsg(transform_imu_frame_to_nav_frame);

        static tf2_ros::TransformBroadcaster broadcaster;
        broadcaster.sendTransform(pose_of_imu_frame_in_nav_frame);

        tf_publishing_rate.sleep();
    }

    return 0;
}

