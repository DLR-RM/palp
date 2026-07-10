//
// Created by fisc_m7 on 1/26/23.
//

#pragma once

// ROS
#include "geometry_msgs/TransformStamped.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/VectorizedFeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class PATrajectoryPlannerUtil {
public:
    PATrajectoryPlannerUtil(const std::shared_ptr<FeatureMap3D> featureMap3D,
                            const sensor_msgs::CameraInfo& camera_info,
                            const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) :
            featureMap3D_(featureMap3D),
            camera_info_(camera_info),
            transform_robot_frame_to_tcp_base_frame_(transform_robot_frame_to_tcp_base_frame) {}

    ~PATrajectoryPlannerUtil() = default;

    const std::shared_ptr<FeatureMap3D> featureMap3D_;
    const sensor_msgs::CameraInfo camera_info_;
    const geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
