//
// Created by fisc_m7 on 1/17/24.
//

#pragma once

// std
#include "thread"

// ros
#include "geometry_msgs/PoseStamped.h"
#include "ros/ros.h"
#include "geometry_msgs/TwistStamped.h"

// tf2
#include "tf2_ros/buffer.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"
#include "palp_trajectory_planning/trajectory_planner/ros/utilROS.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class PanTiltOdometryHelperROS {
public:
    PanTiltOdometryHelperROS(ros::NodeHandle node_handle, std::shared_ptr<tf2_ros::Buffer> tf_buffer) :
        node_handle_(node_handle),
        tf_buffer_(tf_buffer),
        parameters_(std::make_shared<OdometryHelperROSParameters>(ros::NodeHandle{"~"})),
        odometry_publisher_(ros::NodeHandle{"~"}.advertise<geometry_msgs::TwistStamped>("pan_tilt_velocities", 1)) {
        parameters_->fromParamServer();
        velocity_low_pass_filtered_.twist = getZeroTwist();
        odometry_from_tf_thread_ =
                std::make_unique<std::thread>(
                        std::bind(&PanTiltOdometryHelperROS::lookupPanTiltVelocitiesFromTF, this));
    }

    ~PanTiltOdometryHelperROS() {
            odometry_from_tf_thread_->join();
    };

    Eigen::Vector2f getPanTiltAngles() {
        return palp_trajectory_planning::trajectory_planner::getPanTiltAngles(
                    tf_buffer_,
                    parameters_->tcp_base_frame,
                    parameters_->tcp_frame,
                    ros::Duration(parameters_->waitForTransform_timeout));
    }

    Eigen::Vector2f getPanTiltAngularVelocities() {
        boost::mutex::scoped_lock lock(mutex_);
        return Eigen::Vector2f{velocity_low_pass_filtered_.twist.angular.z,
                               velocity_low_pass_filtered_.twist.angular.y};
    }


    void reconfigureRequest(const OdometryHelperROSConfig& config) {
        boost::mutex::scoped_lock lock{mutex_};
        parameters_->fromConfig(config);
        velocity_low_pass_filtered_.twist = getZeroTwist();
    }

private:
    void lowPassFilterVelocity(const geometry_msgs::TwistStamped& twist_unfiltered) {
        if (calculateAngularNorm(twist_unfiltered.twist) < parameters_->odometry_cutoff) {
            velocity_low_pass_filtered_.twist.angular = getZeroTwist().angular;
        } else {
            velocity_low_pass_filtered_.twist.angular.y =
                    parameters_->odometry_lp_alpha * twist_unfiltered.twist.angular.y +
                    (1.0 - parameters_->odometry_lp_alpha) * velocity_low_pass_filtered_.twist.angular.y;

            velocity_low_pass_filtered_.twist.angular.z =
                    parameters_->odometry_lp_alpha * twist_unfiltered.twist.angular.z +
                    (1.0 - parameters_->odometry_lp_alpha) * velocity_low_pass_filtered_.twist.angular.z;
        }

        velocity_low_pass_filtered_.header.stamp = twist_unfiltered.header.stamp;
    }

    void lookupPanTiltVelocitiesFromTF() {
        ros::Rate rate{parameters_->odometry_from_tf_lookup_rate};
        while (node_handle_.ok()) {
            try {
                boost::mutex::scoped_lock lock{mutex_};

                // Using ros::Time::now() will not block the trajectory planning thread,
                // since we look up the tf in a separate thread.
                geometry_msgs::TransformStamped delta_transform_tcp_frame =
                        tf_buffer_->lookupTransform(parameters_->tcp_frame,
                                                    ros::Time::now(),
                                                    parameters_->tcp_frame,
                                          ros::Time::now() - ros::Duration(parameters_->delta_time),
                                                    parameters_->tcp_base_frame,
                                             ros::Duration(parameters_->waitForTransform_timeout));

                geometry_msgs::PoseStamped delta_pose_in_tcp_frame =
                        tf2_helpers::getPoseOfTargetFrameInSourceFrame(delta_transform_tcp_frame);
                lowPassFilterVelocity(
                        getTwistFromDeltaPose(delta_pose_in_tcp_frame, parameters_->delta_time));

                odometry_publisher_.publish(velocity_low_pass_filtered_);
            }
            catch(tf2::LookupException& ex) {
                ROS_ERROR_STREAM("PanTiltOdometryHelperROS: Could not look up transform\n");
                ROS_ERROR_STREAM("No Transform available Error: " << ex.what() << "\n");
            }
            catch(tf2::ConnectivityException& ex) {
                ROS_ERROR_STREAM("PanTiltOdometryHelperROS: Could not look up transform\n");
                ROS_ERROR_STREAM("Connectivity Error: " << ex.what() << "\n");
            }
            catch(tf2::ExtrapolationException& ex) {
                ROS_ERROR_STREAM("PanTiltOdometryHelperROS: Could not look up transform\n");
                ROS_ERROR_STREAM("Extrapolation Error: " << ex.what() << "\n");
            }
            catch(tf2::InvalidArgumentException& ex) {
                ROS_ERROR_STREAM("PanTiltOdometryHelperROS: Could not look up transform\n");
                ROS_ERROR_STREAM("Invalid Argument Error: " << ex.what() << "\n");
            }

            rate.sleep();
        }
    }

    geometry_msgs::TwistStamped getTwistFromDeltaPose(
            const geometry_msgs::PoseStamped& delta_pose_global_frame_in_robot_frame, const double& delta_time) const {
        geometry_msgs::TwistStamped twist_stamped;
        twist_stamped.header = delta_pose_global_frame_in_robot_frame.header;

        // our velocity should only be in pan tilt
        twist_stamped.twist.linear.x = 0;
        twist_stamped.twist.linear.y = 0;
        twist_stamped.twist.linear.z = 0;
        twist_stamped.twist.angular.x = 0;

        twist_stamped.twist.angular.y = delta_pose_global_frame_in_robot_frame.pose.orientation.y / delta_time;
        twist_stamped.twist.angular.z = delta_pose_global_frame_in_robot_frame.pose.orientation.z / delta_time;

        if (calculateAngularNorm(twist_stamped.twist) < parameters_->odometry_cutoff) {
            twist_stamped.twist.angular = getZeroTwist().angular;
        }

        return twist_stamped;
    }

    ros::NodeHandle node_handle_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

    std::shared_ptr<OdometryHelperROSParameters> parameters_;

    ros::Publisher odometry_publisher_;

    geometry_msgs::TwistStamped velocity_low_pass_filtered_;
    std::unique_ptr<std::thread> odometry_from_tf_thread_;
    mutable boost::mutex mutex_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
