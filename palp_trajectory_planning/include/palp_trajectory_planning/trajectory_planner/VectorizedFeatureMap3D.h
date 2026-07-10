//
// Created by fisc_m7 on 3/24/23.
//

// PCL
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "pcl/point_types.h"
#pragma GCC diagnostic pop

// ROS
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "pcl_conversions/pcl_conversions.h"
#pragma GCC diagnostic pop

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/Feature3D.h"
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/visibility_functions.h"

#pragma once

namespace palp_trajectory_planning {
namespace trajectory_planner {

class VectorizedFeatureMap3D : public FeatureMap3D {
public:
    VectorizedFeatureMap3D(const sensor_msgs::CameraInfo& camera_info,
                           const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) :
            FeatureMap3D(camera_info, transform_robot_frame_to_tcp_base_frame) {}

    void getFeatures(Feature3DVector& features) const override {
        features = features_.points;
    };

    void getFeatures(sensor_msgs::PointCloud2& features) const override {
        pcl::toROSMsg(features_, features);
    };

    void setFeatures(const Feature3DVector& features, const bool& overwrite_feature_intensity = true) override {
        features_ = pcl::PointCloud<Feature3D>{static_cast<uint32_t>(features.size()), 1};
        for (int i = 0; i < features.size(); i++){
            features_.at(i) = features.at(i);

            if (overwrite_feature_intensity) {
                features_.at(i).intensity = 1.f;
            }
        }
    }

    //! sets intensity to 1!
    void setFeatures(const sensor_msgs::PointCloud2& features,
                     const bool& overwrite_feature_intensity  = true) override {
        pcl::fromROSMsg(features, features_);

        if (overwrite_feature_intensity) {
            for (auto &feature: features_.points) {
                feature.intensity = 1.f;
            }
        }
    };

    void addFeature(const Feature3D& feature, const bool& overwrite_feature_intensity = true) override {
        features_.push_back(feature);

        if (overwrite_feature_intensity) {
            features_.back().intensity = 1.f;
        }
    }

    void prepareFeatures(const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame) override {
        prepared_features_.clear();

        const cv::Matx34d Rt_projective =
                palp_trajectory_planning::trajectory_planner::getProjectiveTransformationLocalFrameToCameraFrame(
                        joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame_);

        for (const auto &feature : features_.points) {
            if (checkVisibility(Rt_projective, feature)) {
                prepared_features_.push_back(feature);
            }
        }
    }

    /**
     * @brief needs to be called before each trajectory generation cycle, selects features in the feature map that are
     * visible by the start robot pose that is shared by all trajectories of the current planning step
     *
     * @param full_body_trajectory
     */
    void prepareFeatures(const FullBodyTrajectory &full_body_trajectory) {
        trajectory_msgs::JointTrajectoryPoint start_joint_trajectory_point;
        full_body_trajectory.getStartpoint(start_joint_trajectory_point);
        prepareFeatures(start_joint_trajectory_point);
    }

    void getPreparedFeatures(Feature3DVector& features) const override {
        features = prepared_features_.points;
    };

    void getPreparedFeatures(sensor_msgs::PointCloud2& features) const override {
        pcl::toROSMsg(prepared_features_, features);
    };

    float checkCoVisibleFeatures(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame) const override {
        const cv::Matx34d Rt_projective =
                palp_trajectory_planning::trajectory_planner::getProjectiveTransformationLocalFrameToCameraFrame(
                        joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame_);

        float co_visible_features = 0.0;
        for (const auto &feature : prepared_features_.points) {
            if (checkVisibility(Rt_projective, feature)) {
                co_visible_features += feature.intensity;
            }
        }

        return co_visible_features;
    };

    Feature3DVector checkVisibility(const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
                                    const Feature3DVector& features) const override {
        const cv::Matx34d Rt_projective =
                palp_trajectory_planning::trajectory_planner::getProjectiveTransformationLocalFrameToCameraFrame(
                        joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame_);

        Feature3DVector visible_features;
        for (const auto& feature : features) {
            const bool visibility = checkVisibility(Rt_projective, feature);

            if (visibility) {
                visible_features.push_back(feature);
            }
        }

        return visible_features;
    }

    sensor_msgs::PointCloud2 checkVisibility(const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
                                             const sensor_msgs::PointCloud2& features) const override {
        pcl::PointCloud<Feature3D> features_as_pcl;
        pcl::fromROSMsg(features, features_as_pcl);

        const cv::Matx34d Rt_projective =
                palp_trajectory_planning::trajectory_planner::getProjectiveTransformationLocalFrameToCameraFrame(
                        joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame_);

        pcl::PointCloud<Feature3D> visible_features_as_pcl;
        for (const auto& feature : features_as_pcl) {
            const bool visibility = checkVisibility(Rt_projective, feature);

            if (visibility) {
                visible_features_as_pcl.push_back(feature);
            }
        }

        sensor_msgs::PointCloud2 visible_features;
        pcl::toROSMsg(visible_features_as_pcl, visible_features);

        return visible_features;
    }

    void reconfigureRequest(const FeatureMap3DConfig& config) override {
        max_distance_for_co_visibility_ = config.max_distance_for_co_visibility;
    };

private:
    bool checkVisibility(const cv::Matx34d& Rt_projective,
                         const Feature3D& feature_in_local_frame) const {
        const cv::Matx41d feature_in_local_frame_homogeneous{feature_in_local_frame.data[0],
                                                             feature_in_local_frame.data[1],
                                                             feature_in_local_frame.data[2],
                                                             1.0};

        return palp_trajectory_planning::trajectory_planner::checkVisibility(feature_in_local_frame_homogeneous,
                                                                             Rt_projective,
                                                                             camera_intrinsics_,
                                                                             camera_info_.width,
                                                                             camera_info_.height,
                                                                             max_distance_for_co_visibility_);
    }

    pcl::PointCloud<Feature3D> features_;
    pcl::PointCloud<Feature3D> prepared_features_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning