//
// Created by fisc_m7 on 01/13/23.
//

#include "helpers_test_pa_trajectory_planner.h"

// gtest
#include "gtest/gtest.h"

// ROS
#include "nav_msgs/Path.h"
#include "rosbag/bag.h"

// GridMap
#include "grid_map_core/GridMap.hpp"

// TrajectoryPlanner
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/goal_functions.h"
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"
#include "palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h"
#include "palp_trajectory_planning/trajectory_planner/trajectory.h"

// test
#include "helpers_test_trajectory_planner.h"
#include "helpers_test_write_data.h"

using namespace palp_trajectory_planning::trajectory_planner;
using namespace palp_trajectory_planning::costmap_2d;

namespace test_trajectory_planner {

void runLShapedRegressionTest(std::shared_ptr<FeatureMap3D> feature_map_3d,
                              const std::string& results_bag_filename) {
    const std::string results_bag_full_filename = getFullTestOutputName(results_bag_filename);
    removeAll(results_bag_full_filename);

    grid_map::GridMap grid_map = loadGridmap("test/data/grid_map_without_obstacles.bag");
    palp_trajectory_planning::costmap_2d::Costmap2D costmap_2d{grid_map, ros::Time()};
    auto local_planner_util = std::make_shared<LocalPlannerUtil>();
    local_planner_util->setCostMap(costmap_2d);

    auto pa_trajectory_planner_util = std::make_shared<PATrajectoryPlannerUtil>(
            feature_map_3d, getDefaultCameraInfo(), getDefaultTransformRobotFrameToTCPBaseFrame());

    PATrajectoryPlanner pa_trajectory_planner(pa_trajectory_planner_util, local_planner_util);

    PATrajectoryPlannerConfig pa_trajectory_planner_config;
    populateDWAPlannerTestConfig(pa_trajectory_planner_config);
    pa_trajectory_planner_config.sim_time = 1.0;
    pa_trajectory_planner_config.goal_progress_distance_critic = 200.0;
    pa_trajectory_planner_config.goal_progress_k = 2.0;
    pa_trajectory_planner_config.goal_distance_bias = 2.0;
    populateFullBodyTrajectoryGeneratorConfigForPAPlannerTest(pa_trajectory_planner_config);
    populateLShapedPanTiltTestConfig(pa_trajectory_planner_config);
    pa_trajectory_planner_config.prune_plan = true;
    pa_trajectory_planner.reconfigureRequest(pa_trajectory_planner_config);

    geometry_msgs::Point start;
    start.x = -37.5;
    start.y = 37.5;
    geometry_msgs::Point goal;
    goal.x = 37.5;
    goal.y = -37.5;
    const auto global_path = getStraightLinePath(start, goal);
    const auto global_plan = global_path.poses;
    pa_trajectory_planner.setPlanForNewGoal(global_plan);

    geometry_msgs::PoseStamped global_pose;
    global_pose.pose = getGroundBasedRobotPose(static_cast<float>(start.x), static_cast<float>(start.y), 0.0);
    const std::vector<geometry_msgs::Point> footprint = getDefaultFootprint();
    pa_trajectory_planner.updatePlanAndLocalCosts(global_pose, global_plan, footprint);

    geometry_msgs::PoseStamped robot_vel = getPoseStampedAtOrigin();
    Eigen::Vector2f pan_tilt_position = {0.0, 0.33};
    Eigen::Vector2f pan_tilt_velocities = Eigen::Vector2f::Zero();

    Eigen::Vector3f command_body_velocities;
    Eigen::Vector2f command_pan_tilt_velocities;
    FullBodyTrajectory best_full_body_trajectory;
    auto all_explored = std::make_shared<std::vector<FullBodyTrajectory>>();

    std::vector<Feature3DVector> prepared_features;
    std::vector<std::shared_ptr<std::vector<FullBodyTrajectory>>> all_explored_full_body_trajectories;
    std::vector<FullBodyTrajectory> best_full_body_joint_trajectories;
    std::vector<Feature3DVector> co_visible_features_best_full_body_trajectories;
    bool success = true;
    while (success) {
        // the goal distance 10.0 is relative to this map size. LRU has a length of ~20 in this map
        if (getGoalPositionDistance(global_pose, global_plan.back()) < 10.0) {
            break;
        }

        feature_map_3d->prepareFeatures(
                full_body_trajectory::getStaticJointTrajectoryPoint(global_pose.pose, pan_tilt_position));

        success = pa_trajectory_planner.findBestFullBodyTrajectory(global_pose,
                                                                   robot_vel,
                                                                   pan_tilt_position,
                                                                   pan_tilt_velocities,
                                                                   command_body_velocities,
                                                                   command_pan_tilt_velocities,
                                                                   best_full_body_trajectory,
                                                                   all_explored);

        if (!success) {
            break;
        }

        Feature3DVector prepared_features_loop;
        pa_trajectory_planner.getPreparedFeatures(prepared_features_loop);
        prepared_features.emplace_back(prepared_features_loop);

        all_explored_full_body_trajectories.emplace_back(all_explored);
        best_full_body_joint_trajectories.push_back(best_full_body_trajectory);

        trajectory_msgs::JointTrajectoryPoint end_joint_trajectory_point;
        best_full_body_trajectory.getEndpoint(end_joint_trajectory_point);
        co_visible_features_best_full_body_trajectories.emplace_back(
                pa_trajectory_planner.checkVisibility(end_joint_trajectory_point, prepared_features_loop));

        trajectory_msgs::JointTrajectoryPoint joint_trajectory_point;
        best_full_body_trajectory.getEndpoint(joint_trajectory_point);

        global_pose.pose = getGroundBasedRobotPose(static_cast<float>(joint_trajectory_point.positions[0]),
                                                   static_cast<float>(joint_trajectory_point.positions[1]),
                                                   static_cast<float>(joint_trajectory_point.positions[2]));

        robot_vel.pose = getGroundBasedRobotPose(static_cast<float>(joint_trajectory_point.velocities[0]),
                                                 static_cast<float>(joint_trajectory_point.velocities[1]),
                                                 static_cast<float>(joint_trajectory_point.velocities[2]));

        pan_tilt_position << static_cast<float>(joint_trajectory_point.positions[3]),
                static_cast<float>(joint_trajectory_point.positions[4]);
        pan_tilt_velocities << static_cast<float>(joint_trajectory_point.velocities[3]),
                static_cast<float>(joint_trajectory_point.velocities[4]);
    }

    {
        rosbag::Bag bag{results_bag_full_filename, rosbag::bagmode::Write};
        writePathToBag(bag, global_path);

        for (const auto& map : prepared_features) {
            writeFeatureMap3DToBag(bag,
                                   palp_trajectory_planning::trajectory_planner::toROSMsg(map),
                                   "prepared_feature_map");
        }

        // we fill the stamp to associate trajectories generated at the same time step
        for (int i = 0; i < all_explored_full_body_trajectories.size(); i++) {
            std_msgs::Header header;
            header.stamp = ros::TIME_MIN + ros::Duration(i);
            for (auto& full_body_trajectory : *(all_explored_full_body_trajectories[i])) {
                full_body_trajectory.setHeader(header);
            }
        }
        for (const auto& all_explored : all_explored_full_body_trajectories) {
            writeAllExploredToBag(bag, all_explored);
        }

        for (const auto& msg : best_full_body_joint_trajectories) {
            writeFullBodyTrajectoryToBag(bag, msg);
        }

        for (const auto& map : co_visible_features_best_full_body_trajectories) {
            writeFeatureMap3DToBag(bag,
                                   palp_trajectory_planning::trajectory_planner::toROSMsg(map),
                                   "co_visible_feature_map");
        }

        bag.close();
    }
}
}   // namespace test_trajectory_planner

