//
// Created by fisc_m7 on 9/12/22.
//

#include "helpers_test_write_data.h"

// gtest
#include <gtest/gtest.h>

// yaml-cpp
#include "yaml-cpp/yaml.h"

// TestTrajectoryPlanner
#include "helpers_test_trajectory_planner.h"

using namespace test_trajectory_planner;

TEST(WriteData, writeGridMapWithoutObstacles) {
    const auto grid_map = getGridMapWithoutObstacles();
    const std::string filename = "test/data/grid_map_without_obstacles";
    writeGridMapToBagPngAndPfm(grid_map, filename);
}

TEST(WriteData, writeGridMapWithCircularObstacleInFirstQuadrant) {
    const auto grid_map = getGridMapWithCircularObstacleInFirstQuadrant();
    const std::string filename = "test/data/grid_map_with_circular_obstacle_in_first_quadrant";
    writeGridMapToBagPngAndPfm(grid_map, filename);
}

TEST(WriteData, writeLshapedFeatureMap3D) {
    const auto feature_map =
            getLshapedFeatureMap3D(getDefaultCameraInfo(), getDefaultTransformRobotFrameToTCPBaseFrame());
    const std::string filename = "test/data/L_shaped_feature_map";
    writeFeatureMap3DToBag(feature_map, filename);
}

TEST(WriteData, write8DirectionsPaths) {
    const auto paths = get8DirectionsPaths();
    for (auto i : boost::irange(0, static_cast<int>(paths.size()))) {
        const std::string filename = std::string{"test/data/8_directions_path_"} += std::to_string(i);
        writePathToBag(paths.at(i), filename);
    }
}

TEST(WriteData, write8DiretionsTrajectories) {
    const auto trajectories = get8DirectionsTrajectories();
    for (auto i : boost::irange(0, static_cast<int>(trajectories.size()))) {
        const std::string filename = std::string{"test/data/8_directions_trajectories_"} += std::to_string(i);
        writeTrajectoryToBag(trajectories.at(i), filename);
    }
}

TEST(WriteData, write5ViewingDirectionsFullBodyTrajectories) {
    const auto full_body_trajectories = get5ViewingDirectionsFullBodyTrajectories();
    for (auto i : boost::irange(0, static_cast<int>(full_body_trajectories.size()))) {
        const std::string filename =
                std::string{"test/data/5_viewing_directions_full_body_trajectories_"} += std::to_string(i);
        writeFullBodyTrajectoryToBag(full_body_trajectories.at(i), filename);
    }
}

TEST(WriteData, writePOIToBag) {
    geometry_msgs::PoseStamped poi = getPOIForCostFunctionTest();
    writePOIToBag(poi, "test/data/poi_for_cost_function_test");
}

TEST(WriteData, writeDefaulfFootprintAsString) {
    const auto footprint = getDefaultFootPrintAsString();
    const auto pan_tilt_footprint = getDefaultPanTiltFootPrintAsString();

    YAML::Node node;
    node["footprint"] = footprint;
    node["pan_tilt_footprint"] = pan_tilt_footprint;

    std::ofstream outfile("test/data/default_footprint.yaml");
    outfile << node;
}

TEST(WriteData, writeLRUFootprintAsString) {
    const auto footprint = getLRUFootPrintAsString();
    YAML::Node node;
    node["footprint"] = footprint;

    std::ofstream outfile("test/data/LRU_footprint.yaml");
    outfile << node;
}

TEST(WriteData, writeDefaultTransformRobotFrameToTCPBaseFrame) {
    const auto transform_robot_frame_to_tcp_base_frame = getDefaultTransformRobotFrameToTCPBaseFrame();
    writeTransformToBag(transform_robot_frame_to_tcp_base_frame,
                        "test/data/default_transform_robot_frame_to_tcp_base_frame");
}

TEST(WriteData, writeEtnaLRUTransformRobotFrameToTCPBaseFrame) {
    const auto transform_robot_frame_to_tcp_base_frame = getEtnaLRUTransformRobotFrameToTCPBaseFrame();
    writeTransformToBag(transform_robot_frame_to_tcp_base_frame,
                        "test/data/etna_LRU_transform_robot_frame_to_tcp_base_frame");
}

// Run all the tests that were declared with TEST()
int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}