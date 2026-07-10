//
// Created by fisc_m7 on 2/25/24.
//

// STD
#include <mutex>
#include <thread>

// ROS
#include "dynamic_reconfigure/server.h"
#include "geometry_msgs/TransformStamped.h"
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"
#include "ros/ros.h"

// tf2
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

// RMC
#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/ros/utilROS.h"
#include "palp_trajectory_planning/trajectory_planner/ros/FullBodyTrajectoryVisualizer.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

using namespace palp_trajectory_planning::trajectory_planner;

class FullBodyPathVisualizerROS {
public:
    FullBodyPathVisualizerROS(ros::NodeHandle node_handle,
                              std::shared_ptr<tf2_ros::Buffer> tf_buffer) :
                              node_handle_(node_handle),
                              tf_buffer_(tf_buffer),
                              parameters_(std::make_shared<FullBodyPathVisualizerROSParameters>(ros::NodeHandle("~"))),
                              full_body_path_marker_publisher_(
                                      node_handle.advertise<visualization_msgs::MarkerArray>(
                                              "full_body_path_marker", 1)) {
        parameters_->fromParamServer();

        transform_robot_frame_to_tcp_base_frame_ =
                getTransformRobotFrameToTCPBaseFrame(tf_buffer,
                                                     parameters_->tcp_base_frame,
                                                     parameters_->robot_frame,
                                                     ros::Duration(parameters_->waitForTransform_timeout));

        full_body_trajectory_visualizer_ =
                std::make_shared<FullBodyTrajectoryVisualizer>(transform_robot_frame_to_tcp_base_frame_);

        full_body_path_from_tf_thread_ =
                std::make_unique<std::thread>(
                        std::bind(&FullBodyPathVisualizerROS::lookupFullBodyPathFromTfThread, this));

        reconfig_server_ =
                std::make_shared<dynamic_reconfigure::Server<FullBodyPathVisualizerROSConfig>>(ros::NodeHandle{"~"});
        dynamic_reconfigure::Server<FullBodyPathVisualizerROSConfig>::CallbackType cb =
                boost::bind(&FullBodyPathVisualizerROS::reconfigureRequest, this, _1, _2);
        reconfig_server_->setCallback(cb);
    }

    void publishVisualization() {
        full_body_path_marker_publisher_.publish(getVisualizationMarkers());
    }

private:
    visualization_msgs::MarkerArray getVisualizationMarkers() {
        const std::lock_guard<std::mutex> lock(mutex_);

        visualization_msgs::MarkerArray marker_array;

        // for a line strip visualization, we need at least two poses
        if (full_body_path_as_vector_.size() < 2) {
            return marker_array;
        }

        std_msgs::Header header;
        header.frame_id = parameters_->global_frame;
        header.stamp = ros::Time::now();

        int previous_body_marker_full_body_point_id = -1;
        FullBodyTrajectory full_body_path_used_for_body_visualization;
        for (size_t i = 0; i < full_body_path_as_vector_.size(); ++i) {
            if (previous_body_marker_full_body_point_id != -1 &&
                full_body_trajectory::getEuclideanDistance(
                        full_body_path_as_vector_.at(i),
                        full_body_path_as_vector_.at(previous_body_marker_full_body_point_id)) <
                parameters_->visualize_body_markers_distance) {
                continue;
            }

            full_body_path_used_for_body_visualization.addPoint(full_body_path_as_vector_.at(i));

            previous_body_marker_full_body_point_id = static_cast<int>(i);
        }

        auto body_marker =
                full_body_trajectory_visualizer_->getBodyMarker(full_body_path_used_for_body_visualization,
                                                                header,
                                                                visualizers::rgba_to_color(parameters_->marker_color));
        marker_array.markers.push_back(body_marker);

        int previous_camera_marker_full_body_point_id = -1;
        for (size_t i = 0; i < full_body_path_as_vector_.size(); ++i) {
            if (previous_camera_marker_full_body_point_id != -1 &&
                full_body_trajectory::getEuclideanDistance(
                        full_body_path_as_vector_.at(i),
                        full_body_path_as_vector_.at(previous_camera_marker_full_body_point_id)) <
                parameters_->visualize_camera_markers_distance) {
                continue;
            }

            FullBodyTrajectory full_body_path;
            full_body_path.addPoint(full_body_path_as_vector_.at(i));

            // this is a bit hacky, since getCameraMarker generates the marker for the last pose, we pass a path
            // with a single pose and thus get the camera marker for that exact pose
            auto camera_marker = full_body_trajectory_visualizer_->getCameraMarker(
                    full_body_path, header, visualizers::rgba_to_color(parameters_->marker_color));
            camera_marker.id = static_cast<typeof(camera_marker.id)>(i);
            marker_array.markers.push_back(camera_marker);

            previous_camera_marker_full_body_point_id = static_cast<int>(i);
        }

        return marker_array;
    }

    void lookupFullBodyPathFromTfThread() {
        // wait until /clock is received
        ros::Duration().sleep();

        ros::Rate rate{parameters_->full_body_path_from_tf_lookup_rate};
        while (node_handle_.ok()) {
            {
                const std::lock_guard<std::mutex> lock(mutex_);

                geometry_msgs::PoseStamped robot_pose_in_global_frame;
                getRobotPoseInGlobaleFrame(tf_buffer_,
                                           parameters_->robot_frame,
                                           parameters_->global_frame,
                                           ros::Time(0),
                                           ros::Duration(parameters_->waitForTransform_timeout),
                                           robot_pose_in_global_frame);
                const Eigen::Vector2f pan_tilt_angles =
                        getPanTiltAngles(tf_buffer_,
                                         parameters_->tcp_base_frame,
                                         parameters_->tcp_frame,
                                         ros::Duration(parameters_->waitForTransform_timeout));

                full_body_path_as_vector_.push_back(full_body_trajectory::getStaticJointTrajectoryPoint(
                        robot_pose_in_global_frame.pose, pan_tilt_angles));
            }

            rate.sleep();
        }
    }

    void reconfigureRequest(FullBodyPathVisualizerROSConfig &config, uint32_t level) {
         std::lock_guard<std::mutex> lock(mutex_);

        FullBodyTrajectoryVisualizerConfig full_body_trajectory_visualizer_config;
        populateFullBodyTrajectoryVisualizerConfig(config, full_body_trajectory_visualizer_config);
        full_body_trajectory_visualizer_->reconfigureRequest(full_body_trajectory_visualizer_config);

        parameters_->fromConfig(config);

        ROS_INFO_STREAM("Parameters updated:\n" << *parameters_);
    }

    ros::NodeHandle node_handle_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<FullBodyPathVisualizerROSParameters> parameters_;

    std::shared_ptr<FullBodyTrajectoryVisualizer> full_body_trajectory_visualizer_;
    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame_;

    ros::Publisher full_body_path_marker_publisher_;

    std::unique_ptr<std::thread> full_body_path_from_tf_thread_;
    mutable std::mutex mutex_;
    std::vector<trajectory_msgs::JointTrajectoryPoint> full_body_path_as_vector_;

    std::shared_ptr<dynamic_reconfigure::Server<FullBodyPathVisualizerROSConfig>> reconfig_server_;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "full_body_path_visualizer");
    ros::NodeHandle node_handle;
    ros::NodeHandle private_node_handle("~");

    std::shared_ptr<tf2_ros::Buffer> tf_buffer = std::make_shared<tf2_ros::Buffer>(ros::Duration(10));
    tf2_ros::TransformListener tf_listener(*tf_buffer);
    // waiting for the buffer to fill ...
    ros::Rate(1.0).sleep();

    FullBodyPathVisualizerROS full_body_path_visualizer_ros(node_handle, tf_buffer);

    // The number of threads in the spinner is a wild guess. Reasoning is, we don't want to block/deadlock the
    // visualizer by handling reconfigure callbacks.
    ros::AsyncSpinner spinner(2);
    spinner.start();

    auto parameters = FullBodyPathVisualizerROSParameters(private_node_handle);
    parameters.fromParamServer();
    ros::Rate marker_publishing_rate(parameters.marker_publishing_rate);
    while (ros::ok()) {
        full_body_path_visualizer_ros.publishVisualization();
        marker_publishing_rate.sleep();
    }

    return 0;
}