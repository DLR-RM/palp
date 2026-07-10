//
// Created by fisc_m7 on 3/24/23.
//

#pragma once

// ROS
#include "sensor_msgs/CameraInfo.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/TransformStamped.h"

// OpenCV
#include "opencv/cv.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"
#include "palp_trajectory_planning/trajectory_planner/visibility_functions.h"
#include "VectorizedFeatureMap3D.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class CoVisibilityFullBodyTrajectoryCostFunction : public FullBodyTrajectoryCostFunction {
public:
    explicit CoVisibilityFullBodyTrajectoryCostFunction(
            std::shared_ptr<FeatureMap3D> feature_map_3D) : feature_map_3D_(feature_map_3D) {}

    std::string getName() const override {
        return "CoVisibilityFullBodyTrajectoryCostFunction";
    };

    void reconfigureRequest(const PanTiltConfig &config) {
        config_ = config;
        setScale(config.co_visibility_bias);
    }

    /**
     * @brief Scores the full body trajectory
     * @param traj full body trajectory provided in the same frame (local map) as the POI
     * @return returns 0 if scale is set to zero
     */
    double scoreFullBodyTrajectory(FullBodyTrajectory &full_body_trajectory) const override;

    /**
     * @brief needs to be called before each trajectory generation cycle, selects features in the feature map that are
     * visible by the start robot pose that is shared by all trajectories of the current planning step
     *
     * @param start_joint_trajectory_point
     */
    void prepare(const trajectory_msgs::JointTrajectoryPoint& start_joint_trajectory_point) {
        if (feature_map_3D_ != nullptr) {
            feature_map_3D_->prepareFeatures(start_joint_trajectory_point);
        }
    }

    /**
     * @brief needs to be called before each trajectory generation cycle, selects features in the feature map that are
     * visible by the start robot pose that is shared by all trajectories of the current planning step
     *
     * @param full_body_trajectory
     */
    void prepare(const FullBodyTrajectory &full_body_trajectory) {
        trajectory_msgs::JointTrajectoryPoint start_joint_trajectory_point;
        full_body_trajectory.getStartpoint(start_joint_trajectory_point);
        prepare(start_joint_trajectory_point);
    }

    //! gets the currently prepared features (after call to prepare)
    void getPreparedFeatures(Feature3DVector& features) const {
        return feature_map_3D_->getPreparedFeatures(features);
    }

    //! gets the currently prepared features (after call to prepare)
    void getPreparedFeatures(sensor_msgs::PointCloud2& features) const {
        return feature_map_3D_->getPreparedFeatures(features);
    }

    /**
     * @brief For debugging, feed getPreparedFeatures to check for co-visibility.
     *
     * @param joint_trajectory_point_in_local_frame
     * @param features
     * @return
     */
    Feature3DVector checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const Feature3DVector& features) const {
        return feature_map_3D_->checkVisibility(joint_trajectory_point_in_local_frame, features);
    };

    /**
     * @brief For debugging, feed getPreparedFeatures to check for co-visibility.
     *
     * @param joint_trajectory_point_in_local_frame
     * @param features
     * @return
     */
    sensor_msgs::PointCloud2 checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const sensor_msgs::PointCloud2& features) const {
        return feature_map_3D_->checkVisibility(joint_trajectory_point_in_local_frame, features);
    };

private:
    std::shared_ptr<FeatureMap3D> feature_map_3D_;
    PanTiltConfig config_;
};

} // namespace palp_trajectory_planning
} // namespace trajectory_planning