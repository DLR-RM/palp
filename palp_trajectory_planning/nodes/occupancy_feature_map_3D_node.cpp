//
// Created by fisc_m7 on 12/21/23.
//

// ROS
#include "dynamic_reconfigure/server.h"
#include "ros/ros.h"

// TF2
#include "tf2_ros/transform_listener.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/ros/FeatureMap3DROS.h"

using namespace palp_trajectory_planning::trajectory_planner;

int main(int argc, char** argv) {
    ros::init(argc, argv, "occupancy_feature_map_3D");
    ros::NodeHandle node_handle;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer = std::make_shared<tf2_ros::Buffer>(ros::Duration(10));
    tf2_ros::TransformListener tf_listener(*tf_buffer);
    // waiting for the buffer to fill ...
    ros::Rate(1.0).sleep();

    FeatureMap3DROS feature_map_3d_ros(node_handle, tf_buffer);

    std::shared_ptr<dynamic_reconfigure::Server<FeatureMap3DROSConfig>> reconfig_server_ =
            std::make_shared<dynamic_reconfigure::Server<FeatureMap3DROSConfig>>(ros::NodeHandle{"~"});
    auto cb = boost::bind(&FeatureMap3DROS::reconfigure, &feature_map_3d_ros, _1, _2);
    reconfig_server_->setCallback(cb);

    ros::AsyncSpinner spinner(1);
    spinner.start();

    ros::Rate rate(1.0);
    while(ros::ok()) {
        feature_map_3d_ros.setCurrentPosition();
        feature_map_3d_ros.publishFeatureMap3D();
        rate.sleep();
    }

    return 0;
}