//
// Created by fisc_m7 on 12/22/23.
//

#pragma once

// STD
#include <memory>

// ROS
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "pcl_conversions/pcl_conversions.h"
#pragma GCC diagnostic pop
#include "sensor_msgs/PointCloud2.h"

// octomap
#include "octomap/octomap.h"
#include "octomap_msgs/Octomap.h"
#include "octomap_msgs/conversions.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/IntensityOcTree.h"
#include "palp_trajectory_planning/trajectory_planner/RobotCentricIntensityOcTree.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

static void fuseOcotomap(std::shared_ptr<const IntensityOcTree> octree,
                         std::shared_ptr<IntensityOcTree> octree_fused,
                         const float& alpha = 0.5) {
    for (auto it = octree->begin_leafs(); it != octree->end_leafs(); ++it) {
        auto node = octree_fused->search(it.getCoordinate());
        if (node != nullptr) {
            node->intensity_ = alpha * node->intensity_ + (1 - alpha) * it->intensity_;
        } else {
            node = octree_fused->updateNode(it.getCoordinate(), true);
            node->intensity_ = it->intensity_;
        }
    }
}

static void addPointCloudToOctoMap(const Feature3DVector& point_cloud,
                                   std::shared_ptr<IntensityOcTree> octree) {
    for (const auto& point : point_cloud) {
        octomap::point3d octomap_point(point.x, point.y, point.z);
        auto node = octree->search(octomap_point);
        if (node != nullptr) { // we only check if node exists and assume if so, its occupied (not using log)
            node->intensity_ += point.intensity;
        } else {
            node = octree->updateNode(octomap_point, true);
            node->intensity_ = point.intensity;
        }
    }
}

static void addPointCloudToOctoMap(const sensor_msgs::PointCloud2& point_cloud,
                                   std::shared_ptr<IntensityOcTree> octree) {
    //TODO implement conversion IntensityOcTree from/to PointCloud2
    pcl::PointCloud<Feature3D> pcl_point_cloud;
    pcl::fromROSMsg(point_cloud, pcl_point_cloud);
    addPointCloudToOctoMap(pcl_point_cloud.points, octree);
}

static void convertPointCloudToOctoMap(const Feature3DVector& point_cloud,
                                       std::shared_ptr<IntensityOcTree> octree) {
    octree->clear();
    addPointCloudToOctoMap(point_cloud, octree);
}

static void convertPointCloudToOctoMap(const sensor_msgs::PointCloud2& point_cloud,
                                       std::shared_ptr<IntensityOcTree> octree) {
    //TODO implement conversion IntensityOcTree from/to PointCloud2
    pcl::PointCloud<Feature3D> pcl_point_cloud;
    pcl::fromROSMsg(point_cloud, pcl_point_cloud);

    convertPointCloudToOctoMap(pcl_point_cloud.points, octree);
}

static void addOctoMapToPointCloud(std::shared_ptr<const IntensityOcTree> octree,
                                   Feature3DVector& point_cloud) {
    for (auto it = octree->begin_leafs(); it != octree->end_leafs(); ++it) {
        octomap::point3d voxel_center = it.getCoordinate();
        point_cloud.push_back({voxel_center.x(),
                               voxel_center.y(),
                               voxel_center.z(),
                               it->intensity_});
    }
}

static void convertOctoMapToPointCloud(std::shared_ptr<const IntensityOcTree> octree,
                                       Feature3DVector& point_cloud) {
    point_cloud = {};
    addOctoMapToPointCloud(octree, point_cloud);
}

static void convertOctoMapToPointCloud(std::shared_ptr<const IntensityOcTree> octree,
                                       sensor_msgs::PointCloud2& point_cloud) {
    //TODO implement conversion IntensityOcTree from/to PointCloud2
    pcl::PointCloud<Feature3D> pcl_point_cloud;
    convertOctoMapToPointCloud(octree, pcl_point_cloud.points);
    pcl::toROSMsg(pcl_point_cloud, point_cloud);
}

static void fuseOcotomap(std::shared_ptr<const IntensityOcTree> octree,
                         std::shared_ptr<RobotCentricIntensityOcTree> octree_fused,
                         const float& alpha = 0.5) {
    for (auto it = octree->begin_leafs(); it != octree->end_leafs(); ++it) {
        octree_fused->fuseFeature(it.getCoordinate(), it->intensity_, alpha);
    }
}

static void addPointCloudToOctoMap(const Feature3DVector& point_cloud,
                                   std::shared_ptr<RobotCentricIntensityOcTree> octree) {
    for (const auto& point : point_cloud) {
        octree->addFeature({point.x, point.y, point.z}, point.intensity);
    }
}

static void addPointCloudToOctoMap(const sensor_msgs::PointCloud2& point_cloud,
                                   std::shared_ptr<RobotCentricIntensityOcTree> octree) {
    //TODO implement conversion IntensityOcTree from/to PointCloud2
    pcl::PointCloud<Feature3D> pcl_point_cloud;
    pcl::fromROSMsg(point_cloud, pcl_point_cloud);
    addPointCloudToOctoMap(pcl_point_cloud.points, octree);
}

static void convertPointCloudToOctoMap(const Feature3DVector& point_cloud,
                                       std::shared_ptr<RobotCentricIntensityOcTree> octree) {
    octree->octree_->clear();
    addPointCloudToOctoMap(point_cloud, octree);
}

static void convertPointCloudToOctoMap(const sensor_msgs::PointCloud2& point_cloud,
                                       std::shared_ptr<RobotCentricIntensityOcTree> octree) {
    //TODO implement conversion IntensityOcTree from/to PointCloud2
    pcl::PointCloud<Feature3D> pcl_point_cloud;
    pcl::fromROSMsg(point_cloud, pcl_point_cloud);

    convertPointCloudToOctoMap(pcl_point_cloud.points, octree);
}

static void addOctoMapToPointCloud(std::shared_ptr<const RobotCentricIntensityOcTree> octree,
                                   Feature3DVector& point_cloud) {
    octree->addOctoMapToPointCloud(point_cloud);
}

static void convertOctoMapToPointCloud(std::shared_ptr<const RobotCentricIntensityOcTree> octree,
                                       Feature3DVector& point_cloud) {
    point_cloud = {};
    addOctoMapToPointCloud(octree, point_cloud);
}

static void convertOctoMapToPointCloud(std::shared_ptr<const RobotCentricIntensityOcTree> octree,
                                       sensor_msgs::PointCloud2& point_cloud) {
    //TODO implement conversion IntensityOcTree from/to PointCloud2
    pcl::PointCloud<Feature3D> pcl_point_cloud;
    convertOctoMapToPointCloud(octree, pcl_point_cloud.points);
    pcl::toROSMsg(pcl_point_cloud, point_cloud);
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning