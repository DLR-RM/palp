//
// Created by fisc_m7 on 3/24/23.
//

#pragma once

// ROS
#include "geometry_msgs/TransformStamped.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "pcl_conversions/pcl_conversions.h"
#pragma GCC diagnostic pop
#include "sensor_msgs/CameraInfo.h"
#include "sensor_msgs/PointCloud2.h"
#include "trajectory_msgs/JointTrajectoryPoint.h"

// OpenCV
#include "opencv/cv.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/Feature3D.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

using Feature3DVector = std::vector<Feature3D, Eigen::aligned_allocator<Feature3D>>;

static const Feature3DVector fromROSMsg(const sensor_msgs::PointCloud2& features) {
    pcl::PointCloud<Feature3D> features_as_pcl;
    pcl::fromROSMsg(features, features_as_pcl);

    return features_as_pcl.points;
}

static const sensor_msgs::PointCloud2 toROSMsg(const Feature3DVector& features) {
    pcl::PointCloud<Feature3D> features_as_pcl;
    for (const auto& feature : features) {
        features_as_pcl.push_back(feature);
    }

    sensor_msgs::PointCloud2 features_as_sensor_msg;
    pcl::toROSMsg(features_as_pcl, features_as_sensor_msg);

    return features_as_sensor_msg;
}

class FeatureMap3D {
public:
    virtual void getFeatures(Feature3DVector &features) const = 0;

    virtual void getFeatures(sensor_msgs::PointCloud2 &features) const = 0;

    //! overwrites feature intensities to 1 if true, otherwise copies from features
    virtual void setFeatures(const Feature3DVector &features,
                             const bool& overwrite_feature_intensity = true) = 0;

    //! overwrites feature intensities to 1 if true, otherwise copies from features
    virtual void setFeatures(const sensor_msgs::PointCloud2 &features,
                             const bool& overwrite_feature_intensity = true) = 0;

    //! overwrites feature intensities to 1 if true, otherwise copies from features
    virtual void addFeature(const Feature3D &feature,
                            const bool& overwrite_feature_intensity = true) = 0;

    virtual void prepareFeatures(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame) = 0;

    /**
     * @brief needs to be called before each trajectory generation cycle, selects features in the feature map that are
     * visible by the start robot pose that is shared by all trajectories of the current planning step
     *
     * @param full_body_trajectory
     */
    virtual void prepareFeatures(const FullBodyTrajectory &full_body_trajectory) = 0;

    virtual void getPreparedFeatures(Feature3DVector &features) const = 0;

    virtual void getPreparedFeatures(sensor_msgs::PointCloud2 &features) const = 0;

    // TODO add implementation for multiple checks along the trajectory
    // virtual std::vector<float> checkCoVisibleFeatures(
    //        const trajectory_msgs::JointTrajectory& joint_trajectory_in_local_frame,
    //        std::vector<int> = {1, -1} ) const = 0;

    virtual float checkCoVisibleFeatures(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame) const = 0;

    virtual Feature3DVector checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const Feature3DVector& features) const = 0;

    virtual sensor_msgs::PointCloud2 checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const sensor_msgs::PointCloud2& features) const = 0;

    virtual void reconfigureRequest(const FeatureMap3DConfig& config) = 0;

protected:
    FeatureMap3D(const sensor_msgs::CameraInfo& camera_info,
                 const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) :
                 camera_intrinsics_(camera_info.K.data()),
                 camera_info_(camera_info),
                 transform_robot_frame_to_tcp_base_frame_(transform_robot_frame_to_tcp_base_frame),
                 max_distance_for_co_visibility_(std::numeric_limits<double>::infinity()) {};

    double max_distance_for_co_visibility_;

    //todo these are not const to allow copy assign
    cv::Matx33d camera_intrinsics_;
    sensor_msgs::CameraInfo camera_info_;
    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
