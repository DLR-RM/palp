//
// Created by fisc_m7 on 12/11/23.
//

// Octomap
#include "octomap/OcTree.h"
#include "octomap/octomap.h"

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
#include <sensor_msgs/PointCloud2.h>

// octomap
#include <octomap/octomap.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/Feature3D.h"
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/intensity_octree_converter.h"
#include "palp_trajectory_planning/trajectory_planner/RobotCentricIntensityOcTree.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"
#include "palp_trajectory_planning/trajectory_planner/visibility_functions.h"

#pragma once

namespace palp_trajectory_planning {
namespace trajectory_planner {

class OccupancyFeatureMap3D : public FeatureMap3D {

using Position = octomath::Vector3;
using Size = octomath::Vector3;

public:
    OccupancyFeatureMap3D(const sensor_msgs::CameraInfo& camera_info,
                          const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame,
                          const double& voxel_size = 0.05,
                          const Position& position = octomath::Vector3(0, 0, 0),
                          const Size& size = octomath::Vector3(1, 1, 1) * std::numeric_limits<float>::infinity(),
                          const uint nth_pixel = 1,
                          const double& alpha = 0.5) :
            FeatureMap3D(camera_info, transform_robot_frame_to_tcp_base_frame),
            features_(std::make_shared<RobotCentricIntensityOcTree>(voxel_size, position, size)),
            prepared_features_(std::make_shared<RobotCentricIntensityOcTree>(voxel_size, position, size)),
            voxel_size_(voxel_size),
            nth_pixel_(nth_pixel),
            alpha_(alpha) {}

    void getFeatures(Feature3DVector& features) const override {
        convertOctoMapToPointCloud(features_, features);
    }

    void getFeatures(sensor_msgs::PointCloud2& features) const override {
        convertOctoMapToPointCloud(features_, features);
    }

    void getFeatures(octomap_msgs::Octomap& features) const {
        octomap_msgs::binaryMapToMsg(*(features_->octree_), features);
    }

    void setFeatures(const Feature3DVector& features,
                     const bool& overwrite_feature_intensity = true) override {
        convertPointCloudToOctoMap(features, features_);
    }

    void setFeatures(const sensor_msgs::PointCloud2& features,
                     const bool& overwrite_feature_intensity = true) override {
        //TODO implement conversion IntensityOcTree from/to PointCloud2
        pcl::PointCloud<Feature3D> pcl_point_cloud;
        pcl::fromROSMsg(features, pcl_point_cloud);

        convertPointCloudToOctoMap(pcl_point_cloud.points, features_);
    }

    void addFeatures(const Feature3DVector& features,
                     const bool& overwrite_feature_intensity = true) {
        std::shared_ptr<IntensityOcTree> new_features_as_octree =
                std::make_shared<IntensityOcTree>(features_->getVoxelSize());
        addPointCloudToOctoMap(features, new_features_as_octree);
        fuseOcotomap(new_features_as_octree, features_, alpha_);
    }

    void addFeatures(const sensor_msgs::PointCloud2& features,
                     const bool& overwrite_feature_intensity = true) {
        std::shared_ptr<IntensityOcTree> new_features_as_octree =
                std::make_shared<IntensityOcTree>(features_->getVoxelSize());
        addPointCloudToOctoMap(features, new_features_as_octree);
        fuseOcotomap(new_features_as_octree, features_, alpha_);
    }

    void addFeature(const Feature3D& feature,
                    const bool& overwrite_feature_intensity = true) override {
        throw std::logic_error("Function not implemented!");
    }

    /**
     * @brief needs to be called before each trajectory generation cycle, selects features in the feature map that are
     * visible by the start robot pose that is shared by all trajectories of the current planning step
     *
     * @param joint_trajectory_point
     */
    void prepareFeatures(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame) override {
        checkVisibility(joint_trajectory_point_in_local_frame, features_, prepared_features_);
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

    void getPreparedFeatures(Feature3DVector &features) const override {
        convertOctoMapToPointCloud(prepared_features_, features);
    }

    void getPreparedFeatures(sensor_msgs::PointCloud2 &features) const override {
        convertOctoMapToPointCloud(prepared_features_, features);
    }

    void getPreparedFeatures(octomap_msgs::Octomap& features) const {
        octomap_msgs::binaryMapToMsg(*(prepared_features_->octree_), features);
    }

    // TODO add implementation for multiple checks along the trajectory
    // std::vector<float> checkCoVisibleFeatures(
    //        const trajectory_msgs::JointTrajectory& joint_trajectory_in_local_frame,
    //        std::vector<int> = {1, -1} ) const = 0;

    float checkCoVisibleFeatures(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame) const override {
        std::shared_ptr<RobotCentricIntensityOcTree> co_visible_features =
                std::make_shared<RobotCentricIntensityOcTree>(prepared_features_->getVoxelSize(),
                                                              prepared_features_->getPosition(),
                                                              prepared_features_->getSize());
        checkVisibility(joint_trajectory_point_in_local_frame, prepared_features_, co_visible_features);

        float co_visible_features_intensities = 0.0;
        for (const auto& it : *co_visible_features->octree_) {
            co_visible_features_intensities += it.intensity_;
        }

        return co_visible_features_intensities;
    }

    Feature3DVector checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const Feature3DVector& features) const override {
        std::shared_ptr<RobotCentricIntensityOcTree> features_as_octree =
                std::make_shared<RobotCentricIntensityOcTree>(voxel_size_, position_, size_);
        convertPointCloudToOctoMap(features, features_as_octree);

        std::shared_ptr<RobotCentricIntensityOcTree> visible_features_as_octree =
                std::make_shared<RobotCentricIntensityOcTree>(voxel_size_, position_, size_);
        checkVisibility(joint_trajectory_point_in_local_frame, features_as_octree, visible_features_as_octree);

        Feature3DVector visible_features;
        convertOctoMapToPointCloud(visible_features_as_octree, visible_features);

        return visible_features;
    }

    sensor_msgs::PointCloud2 checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const sensor_msgs::PointCloud2& features) const override {
        std::shared_ptr<RobotCentricIntensityOcTree> features_as_octree =
                std::make_shared<RobotCentricIntensityOcTree>(voxel_size_, position_, size_);
        convertPointCloudToOctoMap(features, features_as_octree);

        std::shared_ptr<RobotCentricIntensityOcTree> visible_features_as_octree =
                std::make_shared<RobotCentricIntensityOcTree>(voxel_size_, position_, size_);
        checkVisibility(joint_trajectory_point_in_local_frame, features_as_octree, visible_features_as_octree);

        sensor_msgs::PointCloud2 visible_features;
        convertOctoMapToPointCloud(visible_features_as_octree, visible_features);

        return visible_features;
    }

    void setGeometry(const Position& position, const Size& size) {
        position_ = position;
        size_ = size;
        features_->setGeometry(position, size);
        prepared_features_->setGeometry(position, size);
    }

    void setPosition(const Position& position) {
        position_ = position;
        features_->setPosition(position);
        prepared_features_->setPosition(position);
    }

    void setPosition(const geometry_msgs::Point& position) {
        setPosition({static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z)});
    }

    void getGeometry(Position& position, Size& size) const  {
        position = position_;
        size = size_;
    }

    Position getPosition() const {
        return position_;
    }

    Size getSize() const {
        return size_;
    }

    size_t getNumberOfFeatures() const {
        return features_->getNumberOfFeatures();
    }

    size_t getNumberOfPreparedFeatures() const {
        return prepared_features_->getNumberOfFeatures();
    }

    void reconfigureRequest(const FeatureMap3DConfig& config) override {
        max_distance_for_co_visibility_ = config.max_distance_for_co_visibility;

        if (voxel_size_ != config.voxel_size) {
            voxel_size_ = config.voxel_size;
            features_->setVoxelSize(voxel_size_);
            prepared_features_->setVoxelSize(voxel_size_);
        }

        Size size_from_config{static_cast<float>(config.feature_map_size),
                              static_cast<float>(config.feature_map_size),
                              static_cast<float>(config.feature_map_size)};
        if (!(size_ == size_from_config)) {
            size_ = size_from_config;
            features_->setSize(size_from_config);
            prepared_features_->setSize(size_from_config);
        }

        use_ray_tracing_ = config.use_ray_tracing;
        nth_pixel_ = config.nth_pixel;
        alpha_ = config.feature_map_alpha;
    };

private:
    void checkVisibilityByRaytracing(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const std::shared_ptr<const IntensityOcTree> features,
            std::shared_ptr<IntensityOcTree> visible_features,
            RobotCentricIntensityOcTree::Position position = Position(0, 0, 0)) const {
        visible_features->clear();

        auto transform_local_frame_to_camera_frame = getTransformationLocalFrameToCameraFrame(
                joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame_);
        auto transform_camera_frame_to_local_frame = transform_local_frame_to_camera_frame.inverse();

        auto R = transform_camera_frame_to_local_frame.getBasis();
        Eigen::Matrix3d R_camera_frame_to_local_frame;
        R_camera_frame_to_local_frame << R[0][0], R[0][1], R[0][2],
                                         R[1][0], R[1][1], R[1][2],
                                         R[2][0], R[2][1], R[2][2];

        auto pose_camera_frame_in_local_frame = transform_local_frame_to_camera_frame.inverse();
        auto t_camera_frame_in_source_frame = pose_camera_frame_in_local_frame.getOrigin();
        const octomap::point3d camera_origin_in_local_frame(static_cast<float>(t_camera_frame_in_source_frame.x()),
                                                            static_cast<float>(t_camera_frame_in_source_frame.y()),
                                                            static_cast<float>(t_camera_frame_in_source_frame.z()));

        const octomap::point3d camera_origin_in_octree_frame =
                RobotCentricIntensityOcTree::getCoordinateInOctreeFrame(camera_origin_in_local_frame, position);

        for (int u = 0; u < camera_info_.width; u += nth_pixel_) {
            for (int v = 0; v < camera_info_.height; v += nth_pixel_) {
                // this ray is only a direction without origin
                // (u - cx) / fx, (v - cy) / fy, 1.0)
                Eigen::Vector3d ray_camera_basis((u - camera_info_.K[2]) / camera_info_.K[0],
                                                 (v - camera_info_.K[5]) / camera_info_.K[4],
                                                 1.0);

                Eigen::Vector3d ray_end_local_basis = max_distance_for_co_visibility_ *
                                                      R_camera_frame_to_local_frame * ray_camera_basis.normalized();

                // since the ray is without origin, we don't need to move the ray by the octree's origin.
                // This only works, since the passed IntensityOcTree always has its origin at 0.
                const octomap::point3d ray_end_in_octree_frame = {static_cast<float>(ray_end_local_basis.x()),
                                                                  static_cast<float>(ray_end_local_basis.y()),
                                                                  static_cast<float>(ray_end_local_basis.z())};

                octomap::KeyRay ray_keys;
                features->computeRayKeys(camera_origin_in_octree_frame,
                                         ray_end_in_octree_frame,
                                         ray_keys);

                for (const auto& it : ray_keys) {
                    const auto* node = features->search(it);
                    if (node) {
                        if (features->isNodeOccupied(node)) {
                            auto node_prepared = visible_features->updateNode(it, true);
                            node_prepared->intensity_ = node->intensity_;

                            // we assume that pixels are not opaque
                            break;
                        }
                    }
                }
            }
        }
    }

    void checkVisibilityByProjection(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const std::shared_ptr<const RobotCentricIntensityOcTree> features,
            std::shared_ptr<RobotCentricIntensityOcTree> visible_features) const {
        visible_features->clear();

        const cv::Matx34d Rt_projective =
                palp_trajectory_planning::trajectory_planner::getProjectiveTransformationLocalFrameToCameraFrame(
                        joint_trajectory_point_in_local_frame, transform_robot_frame_to_tcp_base_frame_);

        Feature3DVector features_as_vector;
        convertOctoMapToPointCloud(features, features_as_vector);

        for (const auto& feature : features_as_vector) {
            if (checkVisibility(Rt_projective, feature)) {
                visible_features->addFeature({feature.x, feature.y, feature.z}, feature.intensity);
            }
        }
    }

    void checkVisibility(const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
                         const std::shared_ptr<const RobotCentricIntensityOcTree> features,
                         std::shared_ptr<RobotCentricIntensityOcTree> visible_features) const {
        if (use_ray_tracing_) {
            checkVisibilityByRaytracing(joint_trajectory_point_in_local_frame,
                                    features->octree_,
                                    visible_features->octree_,
                                    features->getPosition());
        } else {
            checkVisibilityByProjection(joint_trajectory_point_in_local_frame,
                                        features,
                                        visible_features);
        }
    }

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

    std::shared_ptr<RobotCentricIntensityOcTree> features_;
    std::shared_ptr<RobotCentricIntensityOcTree> prepared_features_;
    Position position_;
    Size size_;
    double voxel_size_;
    uint nth_pixel_;
    double alpha_;
    bool use_ray_tracing_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning