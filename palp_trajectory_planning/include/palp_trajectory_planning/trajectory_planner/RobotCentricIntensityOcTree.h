//
// Created by fisc_m7 on 12/22/23.
//

#pragma once

// STD
#include <memory>

// Octomap
#include "octomap/octomap.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/IntensityOcTree.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class RobotCentricIntensityOcTree {
public:
    using Position = octomath::Vector3;
    using Size = octomath::Vector3;

    explicit RobotCentricIntensityOcTree(
            const double& resolution = 0.05,
            const Position& position = Position (0, 0, 0),
            const Size& size = Size(1, 1, 1) * std::numeric_limits<float>::infinity()) :
            octree_(std::make_shared<IntensityOcTree>(resolution)),
            voxel_size_(resolution),
            position_(position),
            size_(size) {};

    void setGeometry(const Position& position, const Size& size) {
        RobotCentricIntensityOcTree octree_moved(voxel_size_, position, size);

        for (auto it = octree_->begin_leafs(); it != octree_->end_leafs(); ++it) {
            auto coordinate_in_global_frame = getCoordinateInGlobalFrame(it.getCoordinate());
            octree_moved.addFeature(coordinate_in_global_frame, it->intensity_);
        }

        position_ = octree_moved.getPosition();
        size_ = octree_moved.getSize();
        octree_ = octree_moved.octree_;
    }

    void setVoxelSize(const double& voxel_size) {
        if (voxel_size_ != voxel_size){
            octree_ = std::make_shared<IntensityOcTree>(voxel_size);
            voxel_size_ = voxel_size;
        }
    }

    void setPosition(const Position& position) {
        setGeometry(position, size_);
    }

    void setSize(const Size& size) {
        setGeometry(position_, size);
    }

    bool fuseFeature(const octomath::Vector3& coordinate_in_global_frame, const float& intensity, const float& alpha = 0.5) {
        if (withinBounds(coordinate_in_global_frame)) {
            auto coordinate_in_octree_frame = getCoordinateInOctreeFrame(coordinate_in_global_frame);
            auto node = octree_->search(coordinate_in_octree_frame);
            if (node != nullptr) {
                node->intensity_ = alpha * node->intensity_ + (1.f - alpha) * intensity;
            } else {
                node = octree_->updateNode(coordinate_in_octree_frame, true);
                node->intensity_ = intensity;
            }

            return true;
        } else {
            return false;
        }
    }

    bool addFeature(const octomath::Vector3& coordinate_in_global_frame, const float& intensity) {
        if (withinBounds(coordinate_in_global_frame)) {
            auto coordinate_in_octree_frame = getCoordinateInOctreeFrame(coordinate_in_global_frame);
            auto node = octree_->search(coordinate_in_octree_frame);
            if (node != nullptr) {
                node->intensity_ += intensity;
            } else {
                node = octree_->updateNode(coordinate_in_octree_frame, true);
                node->intensity_ = intensity;
            }

            return true;
        } else {
            return false;
        }
    }

    void addOctoMapToPointCloud(Feature3DVector& point_cloud) const {
        for (auto it = octree_->begin_leafs(); it != octree_->end_leafs(); ++it) {
            auto coordinate_in_global_frame = getCoordinateInGlobalFrame(it.getCoordinate());
            point_cloud.push_back({coordinate_in_global_frame.x(),
                                   coordinate_in_global_frame.y(),
                                   coordinate_in_global_frame.z(),
                                   it->intensity_});
        }
    }

    bool withinBounds(const octomath::Vector3& coordinate_in_global_frame) const {
        return ((position_.x() - size_.x() / 2.0) < coordinate_in_global_frame.x() &&
                (position_.x() + size_.x() / 2.0) > coordinate_in_global_frame.x() &&
                (position_.y() - size_.y() / 2.0) < coordinate_in_global_frame.y() &&
                (position_.y() + size_.y() / 2.0) > coordinate_in_global_frame.y() &&
                (position_.z() - size_.z() / 2.0) < coordinate_in_global_frame.z() &&
                (position_.z() + size_.z() / 2.0) > coordinate_in_global_frame.z());
    }

    octomath::Vector3 getCoordinateInOctreeFrame(const octomath::Vector3& coordinate_in_global_frame) const {
        return getCoordinateInOctreeFrame(coordinate_in_global_frame, getPosition());
    }

    octomath::Vector3 getCoordinateInGlobalFrame(const octomath::Vector3& coordinate_in_octree_frame) const {
        return getCoordinateInGlobalFrame(coordinate_in_octree_frame, getPosition());
    }

    double getVoxelSize() const {
        return voxel_size_;
    }

    Position getPosition() const {
        return position_;
    }

    Size getSize() const {
        return size_;
    }

    size_t getNumberOfFeatures() {
        float number_of_features = 0;
        for (auto it = octree_->begin_leafs(); it != octree_->end_leafs(); ++it) {
            number_of_features += it->intensity_;
        }

        return static_cast<size_t>(number_of_features);
    }

    void clear() {
        octree_->clear();
    }

    std::shared_ptr<IntensityOcTree> octree_;

    static octomath::Vector3 getCoordinateInOctreeFrame(const octomath::Vector3& coordinate_in_global_frame,
                                                        const RobotCentricIntensityOcTree::Position& position) {
        return coordinate_in_global_frame - position;
    }

    static octomath::Vector3 getCoordinateInGlobalFrame(const octomath::Vector3& coordinate_in_octree_frame,
                                                        const RobotCentricIntensityOcTree::Position& position) {
        return coordinate_in_octree_frame + position;
    }

private:
    double voxel_size_;
    Position position_;
    Size size_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning