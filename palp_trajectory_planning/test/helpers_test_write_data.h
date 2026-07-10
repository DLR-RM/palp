//
// Created by fisc_m7 on 9/12/22.
//

#ifndef PALP_TRAJECTORY_PLANNING_HELPERS_TEST_WRITE_GRID_MAPS_H
#define PALP_TRAJECTORY_PLANNING_HELPERS_TEST_WRITE_GRID_MAPS_H

// ROS
#include "geometry_msgs/TransformStamped.h"
#include "nav_msgs/Path.h"
#include "rosbag/bag.h"
#include "rosbag/view.h"

// GridMap
#include "grid_map_cv/GridMapCvConverter.hpp"
#include "grid_map_core/GridMap.hpp"
#include "grid_map_msgs/GridMap.h"
#include "grid_map_msgs/GridMapInfo.h"
#include "grid_map_ros/GridMapRosConverter.hpp"

// OpenCV
#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"

// rmc_local_mapping
#include "rmc_local_mapping/cost_values.h"

// TrajectoryPlanner
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/trajectory.h"
#include "palp_trajectory_planning/trajectory_planner/OccupancyFeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/VectorizedFeatureMap3D.h"

// Costmap2D
#include "palp_trajectory_planning/costmap_2d/grid_map_layers.h"

// TestTrajectoryPlanner
#include "pfm_reader_writer.h"

using namespace palp_trajectory_planning::trajectory_planner;
using namespace palp_trajectory_planning::costmap_2d;

namespace test_trajectory_planner {

inline grid_map::GridMap initializeDefaultGridMap() {
    grid_map::GridMap grid_map{{SINGLE_COST_LAYER_NAME}};
    const grid_map::Length length{200, 200};
    const double resolution = 1.0;
    const grid_map::Position position{grid_map::Position::Zero()};
    grid_map.setGeometry(length, resolution, position);

    return grid_map;
}

inline grid_map::GridMap getGridMapWithoutObstacles() {
    grid_map::GridMap grid_map = initializeDefaultGridMap();
    // cost of 0.1 is considered easily traversable
    grid_map.get(SINGLE_COST_LAYER_NAME).setConstant(0.1);

    return grid_map;
}

inline grid_map::GridMap getGridMapWithCircularObstacleInFirstQuadrant() {
    grid_map::GridMap grid_map = initializeDefaultGridMap();

    // cost of 0.1 is considered easily traversable
    grid_map.get(SINGLE_COST_LAYER_NAME).setConstant(0.1);

    for (grid_map::CircleIterator iterator(grid_map, {25.0, -25.0}, 10.0); !iterator.isPastEnd(); ++iterator) {
        grid_map.at(SINGLE_COST_LAYER_NAME, *iterator) = rmc_local_mapping::LETHAL_OBSTACLE;
    }

    return grid_map;
}

inline void writeGridMapToBag(const grid_map::GridMap& grid_map,
                              const std::string& filename,
                              const ros::Time& time = ros::TIME_MIN) {
    grid_map_msgs::GridMap grid_map_as_message;
    grid_map::GridMapRosConverter::toMessage(grid_map, grid_map_as_message);

    rosbag::Bag bag{filename, rosbag::bagmode::Write};
    bag.write("cost_map", time, grid_map_as_message);
}

inline bool writeGridmapToPng(const grid_map::GridMap& grid_map,
                       const std::string& filename,
                       const float& cost_unknown_cells = 0.5) {
    // Using the default conversion GridMapCvConverter::toImage clamps and rescales the values between the
    // min and max of finite values and non-finite values are set to zero. Furthermore, this rescaling makes high cost
    // values bright and low cost dark. For visualization purposes, however, we wish for the opposite, i.e. black for
    // obstacles and white for free space. Our obstacles non-finite and therefore we replace them first with a high
    // high cost, then let the GridMapCvConverter::toImage to its job and finally invert bright and dark. Furthermore,
    // we replace the values for unknown cost (set to -1 to mark as obstacle, or > 0 for guess)
    grid_map::GridMap grid_map_copy{grid_map};

    grid_map::Matrix& data = grid_map_copy.get(SINGLE_COST_LAYER_NAME);
    for (grid_map::GridMapIterator iterator(grid_map_copy); !iterator.isPastEnd(); ++iterator) {
        const grid_map::Index index(*iterator);
        float& value = data(index(0), index(1));
        if (value == std::numeric_limits<float>::infinity()) {
            value = -1;
        }
        if (std::isnan(value)) {
            value = cost_unknown_cells;
        }
    }
    float max_coeff = data.maxCoeff();
    for (grid_map::GridMapIterator iterator(grid_map_copy); !iterator.isPastEnd(); ++iterator) {
        const grid_map::Index index(*iterator);
        float& value = data(index(0), index(1));
        if (value == -1) {
            value = max_coeff + 1;
        }
    }

    cv::Mat grid_map_as_png_image;
    if (!grid_map::GridMapCvConverter::toImage<u_char, 1>(grid_map_copy, SINGLE_COST_LAYER_NAME, CV_8UC1, grid_map_as_png_image)) {
        return false;
    }

    // We want obstacles to be black, i.e. to be zero in the png.
    cv::bitwise_not(grid_map_as_png_image, grid_map_as_png_image);

    bool success = cv::imwrite(filename, grid_map_as_png_image);

    return success;
}

/*!
 * @brief Initialized grid map from pfm image.
 * @param[in] grid_map_as_pfm_image
 * @param[in] resolution
 * @param[in] position
 * @param[out] grid_map the grid map to be populated.
 * @return true if successful, false otherwise.
 */
template<typename Type_>
static bool matToGridMap(const cv::Mat& grid_map_as_pfm_image,
                         const double& resolution,
                         const grid_map::Position& position,
                         grid_map::GridMap& grid_map)
{
    if (!grid_map::GridMapCvConverter::initializeFromImage(grid_map_as_pfm_image, resolution, grid_map, position)) {
        std::cerr << "Can't initialize grid map from image!" << std::endl;
        return false;
    }
    grid_map.add(SINGLE_COST_LAYER_NAME);

    grid_map::Matrix &data = grid_map[SINGLE_COST_LAYER_NAME];
    for (grid_map::GridMapIterator iterator(grid_map); !iterator.isPastEnd(); ++iterator) {
        grid_map::Index gridMapIndex(*iterator);
        const grid_map::Index imageIndex = iterator.getUnwrappedIndex();
        const Type_ cost = grid_map_as_pfm_image.at<Type_>(imageIndex(0), imageIndex(1));
        data(gridMapIndex(0), gridMapIndex(1)) = static_cast<float>(cost);
    }

    return true;
}

inline bool loadGridmapFromPfm(const std::string& filename,
                               const double& resolution,
                               const grid_map::Position& position,
                               grid_map::GridMap& grid_map) {
    const cv::Mat map_as_mat = read_pfm(filename);

    return matToGridMap<float>(map_as_mat, resolution, position, grid_map);
}

/*!
 * Creates a cv mat from a grid map layer. This is based on grid_map::GridMapCvConverter::toImage.
 * @param[in] grid map to be added.
 * @param[in] layer the layer that is converted to the image.
 * @param[out] image the image to be populated.
 * @return true if successful, false otherwise.
 */
template<typename Type_>
static bool gridMaptoMat(const grid_map::GridMap& gridMap, const std::string& layer, cv::Mat& image) {
    // Initialize image.
    if (gridMap.getSize()(0) > 0 && gridMap.getSize()(1) > 0) {
        image = cv::Mat::zeros(gridMap.getSize()(0), gridMap.getSize()(1), CV_32FC1);
    } else {
        std::cerr << "Invalid grid map?" << std::endl;
        return false;
    }
    const grid_map::Matrix &data = gridMap[layer];

    for (grid_map::GridMapIterator iterator(gridMap); !iterator.isPastEnd(); ++iterator) {
        const grid_map::Index index(*iterator);
        const float &value = data(index(0), index(1));
        const Type_ imageValue = (Type_) value;
        const grid_map::Index imageIndex(iterator.getUnwrappedIndex());
        image.at<Type_>(imageIndex(0), imageIndex(1)) = imageValue;
    }

    return true;
}

inline bool writeGridmapToPfm(const grid_map::GridMap& grid_map, const std::string& filename) {
    cv::Mat aggrgated_cost_layer_as_mat;
    if (!gridMaptoMat<float>(grid_map, SINGLE_COST_LAYER_NAME, aggrgated_cost_layer_as_mat)) {
        std::cerr << "Can't convert grid map layer to float image!" << std::endl;
        return false;
    }

    return write_pfm(aggrgated_cost_layer_as_mat, filename);
}

inline bool writeSubmapToPfm(const grid_map::GridMap& full_map,
                             const grid_map::GridMap& submap,
                             const std::string& filename) {
    grid_map::GridMap submap_visualization{full_map};
    submap_visualization.clearAll();
    submap_visualization.addDataFrom(submap, false, true, true);

    return writeGridmapToPfm(submap_visualization, filename);
}

inline void writeGridMapToBagPngAndPfm(const grid_map::GridMap& grid_map, const std::string& filename) {
    writeGridMapToBag(grid_map, filename + ".bag");
    writeGridmapToPng(grid_map, filename + ".png");
    writeGridmapToPfm(grid_map, filename + ".pfm");
}

inline VectorizedFeatureMap3D getLshapedFeatureMap3D(
        const sensor_msgs::CameraInfo& camera_info,
        const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) {
    auto grid_map = initializeDefaultGridMap();
    VectorizedFeatureMap3D feature_map {camera_info, transform_robot_frame_to_tcp_base_frame};
    srand(0);
    for (grid_map::GridMapIterator iterator(grid_map); !iterator.isPastEnd(); ++iterator) {
        grid_map::Position position;
        grid_map.getPosition({*iterator}, position);
        if ((rand() % 10 < 5) && !(position.x() <= 25 && position.y() <= 25)) {
            feature_map.addFeature({static_cast<float>(position.x()), static_cast<float>(position.y()), 0.0, 1.0});
        }
    }

    return feature_map;
}

inline void writeFeatureMap3DToBag(rosbag::Bag& bag,
                                   const sensor_msgs::PointCloud2& feature_map,
                                   const std::string topic = "feature_map",
                                   const ros::Time& time = ros::TIME_MIN) {
    bag.write(topic, time, feature_map);
}

inline void writeFeatureMap3DToBag(const sensor_msgs::PointCloud2& feature_map,
                                   const std::string& filename,
                                   const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    writeFeatureMap3DToBag(bag, feature_map, "feature_map", time);
}

inline void writeFeatureMap3DToBag(rosbag::Bag& bag,
                                   const FeatureMap3D& feature_map,
                                   const std::string topic = "feature_map",
                                   const ros::Time& time = ros::TIME_MIN) {
    sensor_msgs::PointCloud2 features;
    feature_map.getFeatures(features);
    writeFeatureMap3DToBag(bag, features, topic, time);
}

inline void writeFeatureMap3DToBag(const FeatureMap3D& feature_map,
                                   const std::string& filename,
                                   const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    writeFeatureMap3DToBag(bag, feature_map, "feature_map", time);
}

//inline void writeOccupancyFeatureMap3DToBag(const OccupancyFeatureMap3D& feature_map,
//                                            const std::string& filename,
//                                            const ros::Time& time = ros::TIME_MIN,
//                                            const bool write_binary = true) {
//    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
//    octomap_msgs::Octomap msg;
//    feature_map.getFeatures(msg);
//
//    if (!write_binary) {
//        msg.binary = false;
//        msg.data = {};
//    }
//
//    bag.write("feature_map", time, msg);
//}


inline void writePathToBag(const nav_msgs::Path& path,
                           const std::string& filename,
                           const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    bag.write("plan", time, path);
}

inline void writePathToBag(rosbag::Bag& bag,
                           const nav_msgs::Path& path,
                           const ros::Time& time = ros::TIME_MIN) {
    bag.write("plan", time, path);
}

inline void writeTrajectoryToBag(const Trajectory& trajectory,
                                 const std::string& filename,
                                 const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    bag.write("trajectory", time, trajectory.asJointTrajectory());
}

inline void writeFullBodyTrajectoryToBag(const FullBodyTrajectory& full_body_trajectory,
                                         const std::string& filename,
                                         const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    bag.write("full_body_trajectory", time, full_body_trajectory.getJointTrajectory());
}

inline void writeFullBodyTrajectoryToBag(rosbag::Bag& bag,
                                         const FullBodyTrajectory& full_body_trajectory,
                                         const ros::Time& time = ros::TIME_MIN) {
    bag.write("full_body_trajectory", time, full_body_trajectory.getJointTrajectory());
}

inline void writeAllExploredToBag(rosbag::Bag& bag,
                                  std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored,
                                  const ros::Time& time = ros::TIME_MIN) {
        for (const auto& full_body_trajectory : *all_explored) {
            bag.write("all_explored",
                      full_body_trajectory.getHeader().stamp,
                      full_body_trajectory.getJointTrajectory());
        }
}

inline void writeTransformToBag(const geometry_msgs::TransformStamped& transform_stamped,
                                const std::string& filename,
                                const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    bag.write("transform", time, transform_stamped);
}

inline void writePOIToBag(const geometry_msgs::PoseStamped& poi,
                          const std::string& filename,
                          const ros::Time& time = ros::TIME_MIN) {
    rosbag::Bag bag{filename + ".bag", rosbag::bagmode::Write};
    bag.write("poi", time, poi);
}

inline void writePOIToBag(rosbag::Bag& bag,
                          const geometry_msgs::PoseStamped& poi,
                          const ros::Time& time = ros::TIME_MIN) {
    bag.write("poi", time, poi);
}

inline nav_msgs::Path readPathFromBag(const std::string& filename, const std::string& topic = "plan") {
    rosbag::Bag bag;
    bag.open(filename);

    nav_msgs::Path plan;
    for(rosbag::MessageInstance const m: rosbag::View(bag))
    {
        auto pointer = m.instantiate<nav_msgs::Path>();
        plan = *pointer;
    }
    bag.close();

    return plan;
}

}   // namespace test_trajectory_planner

inline std::string getTestDataOutputDirector() {
    return "test/data/output/";
}

inline std::string getFullTestOutputName(const std::string& test_name) {
    return getTestDataOutputDirector() + test_name;
}

inline void removeAll(const std::string& filename_pattern) {
    std::string command = "rm -f";
    system(command.append(" " + filename_pattern).c_str());
}

#endif //PALP_TRAJECTORY_PLANNING_HELPERS_TEST_WRITE_GRID_MAPS_H
