//
// Created by fisc_m7 on 1/5/24.
//

#pragma once

// Eige
#include "Eigen/Core"

// ros
#include "ros/ros.h"
#include "sensor_msgs/CameraInfo.h"
#include "sensor_msgs/point_cloud2_iterator.h"

// tf2
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Matrix3x3.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"
#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

// trajectory_planning
#include "palp_trajectory_planning/trajectory_planner/trajectory.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

inline sensor_msgs::CameraInfo getCameraInfo(ros::NodeHandle node_handle) {
    const std::string camera_info_topic = "pan_tilt_camera/left/camera_info";
    sensor_msgs::CameraInfo::ConstPtr camera_info_msg;
    while(!camera_info_msg) {
        camera_info_msg = ros::topic::waitForMessage<sensor_msgs::CameraInfo>(
                camera_info_topic, node_handle, ros::Duration(1.0));
        ROS_WARN_STREAM("Waiting for camera info on topic " + camera_info_topic << " ...");
    }

    return sensor_msgs::CameraInfo(*camera_info_msg);
}

inline geometry_msgs::TransformStamped getTransformRobotFrameToTCPBaseFrame(std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                                                            const std::string& tcp_base_frame,
                                                                            const std::string& robot_frame,
                                                                            const ros::Duration& timeout) {
    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame;
    while (!tf2_ros_helpers::lookupTransform(tcp_base_frame, robot_frame, ros::Time(),
                                             timeout, *tf_buffer,
                                             transform_robot_frame_to_tcp_base_frame)) {}

    return transform_robot_frame_to_tcp_base_frame;
}

inline void getPanTiltAngles(const geometry_msgs::TransformStamped& transform_tcp_frame_to_tcp_base_frame,
                             double& pan,
                             double& tilt) {
    tf2::Quaternion tfQuaternion;
    tf2::fromMsg(transform_tcp_frame_to_tcp_base_frame.transform.rotation, tfQuaternion);

    double roll;
    tf2::Matrix3x3(tfQuaternion).getRPY(roll, tilt, pan);
}

inline void getPanTiltAngles(std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                             const std::string& tcp_base_frame,
                             const std::string& tcp_frame,
                             const ros::Duration& timeout,
                             double& pan,
                             double& tilt) {
    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame;
    while (!tf2_ros_helpers::lookupTransform(tcp_base_frame, tcp_frame, ros::Time(),
                                             timeout, *tf_buffer,
                                             transform_robot_frame_to_tcp_base_frame)) {}

    getPanTiltAngles(transform_robot_frame_to_tcp_base_frame, pan, tilt);
}

inline Eigen::Vector2f getPanTiltAngles(std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                        const std::string& tcp_base_frame,
                                        const std::string& tcp_frame,
                                        const ros::Duration& timeout) {
    double pan;
    double tilt;
    getPanTiltAngles(tf_buffer, tcp_base_frame, tcp_frame, timeout, pan, tilt);

    Eigen::Vector2f pan_tilt_positions;
    pan_tilt_positions.x() = pan;
    pan_tilt_positions.y() = tilt;

    return pan_tilt_positions;
}

inline bool getRobotPoseInGlobaleFrame(std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                       const std::string& robot_frame,
                                       const std::string& global_frame,
                                       const ros::Time time,
                                       const ros::Duration& timeout,
                                       geometry_msgs::PoseStamped& robot_pose_in_global_frame) {
    geometry_msgs::TransformStamped transform_global_to_robot;
    if(!tf2_ros_helpers::lookupTransform(robot_frame,
                                         global_frame,
                                         time,
                                         timeout,
                                         *tf_buffer,
                                         transform_global_to_robot)) {
        ROS_ERROR_STREAM("Can't get robot pose.");
        return false;
    }

    robot_pose_in_global_frame =
            tf2_helpers::getPoseOfTargetFrameInSourceFrame(transform_global_to_robot);

    return true;
}

inline void publishTrajectories(const std::vector<Trajectory>& trajectories,
                                const std::string& global_frame,
                                const ros::Publisher& trajectories_pub_) {
    if(trajectories_pub_.getNumSubscribers() > 0)
    {
        sensor_msgs::PointCloud2 traj_cloud;
        traj_cloud.header.frame_id = global_frame;
        traj_cloud.header.stamp = ros::Time::now();

        sensor_msgs::PointCloud2Modifier cloud_mod(traj_cloud);
        cloud_mod.setPointCloud2Fields(5, "x", 1, sensor_msgs::PointField::FLOAT32,
                                       "y", 1, sensor_msgs::PointField::FLOAT32,
                                       "z", 1, sensor_msgs::PointField::FLOAT32,
                                       "theta", 1, sensor_msgs::PointField::FLOAT32,
                                       "cost", 1, sensor_msgs::PointField::FLOAT32);

        unsigned int num_points = 0;
        for(const auto& trajectory: trajectories) //std::vector<Trajectory>::iterator t=trajectories.begin(); t != trajectories.end(); ++t)
        {
            if (trajectory.cost_<0)
                continue;
            num_points += trajectory.getPointsSize();
        }

        cloud_mod.resize(num_points);
        sensor_msgs::PointCloud2Iterator<float> iter_x(traj_cloud, "x");
        for(const auto& trajectory: trajectories)
        {
            if(trajectory.cost_<0)
                continue;
            // Fill out the plan
            for(unsigned int i = 0; i < trajectory.getPointsSize(); ++i) {
                double p_x, p_y, p_th;
                trajectory.getPoint(i, p_x, p_y, p_th);
                iter_x[0] = p_x;
                iter_x[1] = p_y;
                iter_x[2] = 0.0;
                iter_x[3] = p_th;
                iter_x[4] = trajectory.cost_;
                ++iter_x;
            }
        }
        trajectories_pub_.publish(traj_cloud);
    }
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning