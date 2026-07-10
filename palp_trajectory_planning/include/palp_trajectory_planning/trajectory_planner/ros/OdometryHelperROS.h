/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: TKruse
 *********************************************************************/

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
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"
#include "palp_trajectory_planning/trajectory_planner/OdometryHelper.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class OdometryHelperROS {
public:
    OdometryHelperROS(ros::NodeHandle node_handle, std::shared_ptr<tf2_ros::Buffer> tf_buffer) :
        node_handle_(node_handle),
        tf_buffer_(tf_buffer),
        parameters_(std::make_shared<OdometryHelperROSParameters>(ros::NodeHandle{"~"})),
        odometry_publisher_(ros::NodeHandle{"~"}.advertise<geometry_msgs::TwistStamped>("odom_filtered", 1)) {
        parameters_->fromParamServer();
        subscriber_odometry_ =
                node_handle.subscribe("odom", 1, &OdometryHelperROS::odometryCallback, this);
        odometry_from_tf_thread_ =
                std::make_unique<std::thread>(std::bind(&OdometryHelperROS::lookupOdometryFromTF, this));
        odometry_helper.reconfigure(parameters_->odometry_lp_alpha,
                                    parameters_->odometry_cutoff,
                                    parameters_->ignore_odometry);
    }

    ~OdometryHelperROS() {
            odometry_from_tf_thread_->join();
    };

    OdometryHelper odometry_helper;

    void reconfigureRequest(const OdometryHelperROSConfig& config) {
        boost::mutex::scoped_lock lock{parameters_mutex_};
        parameters_->fromConfig(config);
        odometry_helper.reconfigure(config.odometry_lp_alpha, config.odometry_cutoff, config.ignore_odometry);
        //TODO if get_odometry_from_tf_lookup start thread and join otherwise
    }

private:
    void odometryCallback(const nav_msgs::Odometry& msg) {
        if (!parameters_->get_odometry_from_tf_lookup) {
            odometry_helper.odometryCallback(msg);
        }
    }

    void lookupOdometryFromTF() {
        // wait until /clock is received
        ros::Duration().sleep();

        ros::Rate rate{parameters_->odometry_from_tf_lookup_rate};
        while (node_handle_.ok()) {
            if (parameters_->get_odometry_from_tf_lookup) {
                try {
                    boost::mutex::scoped_lock lock{parameters_mutex_};

                    // Using ros::Time::now() will not block the trajectory planning thread,
                    // since we look up the tf in a separate thread.
                    geometry_msgs::TransformStamped delta_transform_robot_frame = tf_buffer_->lookupTransform(
                            parameters_->robot_frame, ros::Time::now(),
                            parameters_->robot_frame, ros::Time::now() - ros::Duration(parameters_->delta_time),
                            parameters_->global_frame, ros::Duration(parameters_->waitForTransform_timeout));
                    geometry_msgs::PoseStamped delta_pose_robot_frame =
                            tf2_helpers::getPoseOfTargetFrameInSourceFrame(delta_transform_robot_frame);
                    odometry_helper.odometryCallback(
                            getOdometryFromDeltaPose(delta_pose_robot_frame, parameters_->delta_time));
                    odometry_publisher_.publish(getTwistFromDeltaPose(delta_pose_robot_frame, parameters_->delta_time));
                }
                catch (tf2::LookupException &ex) {
                    ROS_ERROR_STREAM("OdometryHelperROS: Could not look up transform\n");
                    ROS_ERROR_STREAM("No Transform available Error: " << ex.what() << "\n");
                }
                catch (tf2::ConnectivityException &ex) {
                    ROS_ERROR_STREAM("OdometryHelperROS: Could not look up transform\n");
                    ROS_ERROR_STREAM("Connectivity Error: " << ex.what() << "\n");
                }
                catch (tf2::ExtrapolationException &ex) {
                    ROS_ERROR_STREAM("OdometryHelperROS: Could not look up transform\n");
                    ROS_ERROR_STREAM("Extrapolation Error: " << ex.what() << "\n");
                }
                catch (tf2::InvalidArgumentException &ex) {
                    ROS_ERROR_STREAM("OdometryHelperROS: Could not look up transform\n");
                    ROS_ERROR_STREAM("Invalid Argument Error: " << ex.what() << "\n");
                }
            }

            rate.sleep();
        }
    }

    nav_msgs::Odometry getOdometryFromDeltaPose(const geometry_msgs::PoseStamped& delta_pose,
                                                const double& delta_time) const {
        nav_msgs::Odometry odometry;
        odometry.header.stamp = delta_pose.header.stamp;
        odometry.child_frame_id = delta_pose.header.frame_id;

        odometry.twist.twist.linear.x = delta_pose.pose.position.x / delta_time;
        odometry.twist.twist.linear.y = delta_pose.pose.position.y / delta_time;
        odometry.twist.twist.linear.z = delta_pose.pose.position.z / delta_time;

        if (calculateLinearNorm(odometry.twist.twist) < parameters_->odometry_cutoff) {
            odometry.twist.twist.linear = getZeroTwist().linear;
        }

        odometry.twist.twist.angular.x = delta_pose.pose.orientation.x / delta_time;
        odometry.twist.twist.angular.y = delta_pose.pose.orientation.y / delta_time;
        odometry.twist.twist.angular.z = delta_pose.pose.orientation.z / delta_time;

        if (calculateAngularNorm(odometry.twist.twist) < parameters_->odometry_cutoff) {
            odometry.twist.twist.angular = getZeroTwist().angular;
        }

        return odometry;
    }

    geometry_msgs::TwistStamped getTwistFromDeltaPose(const geometry_msgs::PoseStamped& delta_pose,
                                                      const double& delta_time) const {
        geometry_msgs::TwistStamped twist_stamped;
        twist_stamped.header = delta_pose.header;

        twist_stamped.twist.linear.x = delta_pose.pose.position.x / delta_time;
        twist_stamped.twist.linear.y = delta_pose.pose.position.y / delta_time;
        twist_stamped.twist.linear.z = delta_pose.pose.position.z / delta_time;

        if (calculateLinearNorm(twist_stamped.twist) < parameters_->odometry_cutoff) {
            twist_stamped.twist.linear = getZeroTwist().linear;
        }

        twist_stamped.twist.angular.x = delta_pose.pose.orientation.x / delta_time;
        twist_stamped.twist.angular.y = delta_pose.pose.orientation.y / delta_time;
        twist_stamped.twist.angular.z = delta_pose.pose.orientation.z / delta_time;

        if (calculateAngularNorm(twist_stamped.twist) < parameters_->odometry_cutoff) {
            twist_stamped.twist.angular = getZeroTwist().angular;
        }

        return twist_stamped;
    }

    ros::NodeHandle node_handle_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

    std::shared_ptr<OdometryHelperROSParameters> parameters_;
    mutable boost::mutex parameters_mutex_;

    //! subscriber to "odometry" topic
    ros::Subscriber subscriber_odometry_;

    std::unique_ptr<std::thread> odometry_from_tf_thread_;
    ros::Publisher odometry_publisher_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
