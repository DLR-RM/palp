//
// Created by fisc_m7 on 12/11/23.
//

#include <palp_trajectory_planning/trajectory_planner/OccupancyFeatureMap3D.h>

// gtest
#include <gtest/gtest.h>

// costmap_2d
#include <palp_trajectory_planning/costmap_2d/Costmap2D.h>

// trajectory_planner
#include <palp_trajectory_planning/trajectory_planner/CoVisibilityFullBodyTrajectoryCostFunction.h>
#include "palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h"

// test
#include <helpers_test_trajectory_planner.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(FeatureMap3D, OccupancyFeatureMap3DCoVisibilityTest) {
    const std::string full_test_name = getFullTestOutputName("occupancy_feature_map_3D_co_visibility_test_");
    removeAll( full_test_name + "*");

    const VectorizedFeatureMap3D vectorized_feature_map(
            getLshapedFeatureMap3D(getDefaultCameraInfo(),getDefaultTransformRobotFrameToTCPBaseFrame()));

    std::shared_ptr<OccupancyFeatureMap3D> feature_map_3d =
            std::make_shared<OccupancyFeatureMap3D>(getDefaultCameraInfo(),
                                                    getDefaultTransformRobotFrameToTCPBaseFrame());
    FeatureMap3DConfig feature_map_3D_config;
    populateFeatureMap3DTestConfig(feature_map_3D_config);
    feature_map_3d->reconfigureRequest(feature_map_3D_config);

    Feature3DVector features_world;
    vectorized_feature_map.getFeatures(features_world);
    feature_map_3d->setFeatures(features_world);

    // we use this to test the voxelization of the feature map
    Feature3DVector features;
    feature_map_3d->getFeatures(features);

    CoVisibilityFullBodyTrajectoryCostFunction co_visibility_cost{
            static_cast<std::shared_ptr<FeatureMap3D>>(feature_map_3d)};

    PanTiltConfig config;
    populateCoVisibilityPanTiltTestConfig(config);
    co_visibility_cost.reconfigureRequest(config);

    std::vector<FullBodyTrajectory> full_body_trajectories = get5ViewingDirectionsFullBodyTrajectories();

    feature_map_3d->prepareFeatures(full_body_trajectories[0]);
    Feature3DVector prepared_features;
    co_visibility_cost.getPreparedFeatures(prepared_features);

    double min_cost = std::numeric_limits<double>::infinity();
    std::size_t min_cost_i_traj;
    std::vector<Feature3DVector> all_explored_co_visible_features{};

    for(std::size_t i_traj = 0; i_traj < full_body_trajectories.size(); ++i_traj) {
        FullBodyTrajectory& full_body_trajectory = full_body_trajectories[i_traj];
        double cost = co_visibility_cost.scoreFullBodyTrajectory(full_body_trajectory);
        EXPECT_GE(cost, 0.0);

        if (cost < min_cost) {
            min_cost = cost;
            min_cost_i_traj = i_traj;
        }

        trajectory_msgs::JointTrajectoryPoint end_joint_trajectory_point;
        full_body_trajectory.getEndpoint(end_joint_trajectory_point);

        Feature3DVector co_visible_features = co_visibility_cost.checkVisibility(end_joint_trajectory_point, prepared_features);
        all_explored_co_visible_features.push_back(co_visible_features);
    }

    // full body trajectory 2 (0 degrees in pan) should have most co visible features.
    EXPECT_EQ(2, min_cost_i_traj);

    for (auto i : boost::irange(0, static_cast<int>(full_body_trajectories.size()))) {
        const std::string filename = full_test_name + "trajectories_" += std::to_string(i);
        writeFullBodyTrajectoryToBag(full_body_trajectories.at(i), filename);
    }

    {
        const std::string filename = full_test_name + "feature_map";
        writeFeatureMap3DToBag(palp_trajectory_planning::trajectory_planner::toROSMsg(features), filename);
    }

    {
        const std::string filename = full_test_name + "prepared_feature_map";
        writeFeatureMap3DToBag(palp_trajectory_planning::trajectory_planner::toROSMsg(prepared_features), filename);
    }

    for (auto i : boost::irange(0, static_cast<int>(all_explored_co_visible_features.size()))) {
        const std::string filename =
                full_test_name + "co_visible_feature_map_" += std::to_string(i);
        writeFeatureMap3DToBag(
                palp_trajectory_planning::trajectory_planner::toROSMsg(all_explored_co_visible_features.at(i)),
                filename);
    }
}

TEST(FeatureMap3D, OccupancyFeatureMap3DLShapedRegressionTest) {
    const std::string results_bag_filename = "occupancy_feature_map_3D_L_shaped_regression_test.bag";
    const std::string results_bag_full_filename = getFullTestOutputName(results_bag_filename);
    removeAll(results_bag_full_filename);

    const VectorizedFeatureMap3D vectorized_feature_map(
            getLshapedFeatureMap3D(getDefaultCameraInfo(),getDefaultTransformRobotFrameToTCPBaseFrame()));

    std::shared_ptr<OccupancyFeatureMap3D> feature_map_3d =
            std::make_shared<OccupancyFeatureMap3D>(getDefaultCameraInfo(),
                                                    getDefaultTransformRobotFrameToTCPBaseFrame());
    FeatureMap3DConfig feature_map_3D_config;
    populateLShapedFeatureMap3DTestConfig(feature_map_3D_config);
    feature_map_3d->reconfigureRequest(feature_map_3D_config);

    geometry_msgs::Point start;
    start.x = -37.5;
    start.y = 37.5;
    feature_map_3d->setPosition({static_cast<float>(start.x),
                                        static_cast<float>(start.y),
                                        0.0});

    Feature3DVector features_world;
    vectorized_feature_map.getFeatures(features_world);
    feature_map_3d->setFeatures(features_world);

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
    Eigen::Vector2f pan_tilt_position = {0.0, 0.0};
    Eigen::Vector2f pan_tilt_velocities = Eigen::Vector2f::Zero();

    Eigen::Vector3f command_body_velocities;
    Eigen::Vector2f command_pan_tilt_velocities;
    FullBodyTrajectory best_full_body_trajectory;
    auto all_explored = std::make_shared<std::vector<FullBodyTrajectory>>();

    std::vector<Feature3DVector> robot_centric_features;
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

        if ((feature_map_3d->getPosition() -
            octomath::Vector3(static_cast<float>(global_pose.pose.position.x),
                              static_cast<float>(global_pose.pose.position.y),
                              static_cast<float>(global_pose.pose.position.z))).norm_sq() > 1.0) {
            feature_map_3d->setPosition(global_pose.pose.position);
            feature_map_3d->setFeatures(features_world);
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

        Feature3DVector features_loop;
        feature_map_3d->getFeatures(features_loop);
        robot_centric_features.emplace_back(features_loop);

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

        for (const auto& map : robot_centric_features) {
            writeFeatureMap3DToBag(bag,
                                   palp_trajectory_planning::trajectory_planner::toROSMsg(map),
                                   "robot_centric_feature_map");
        }

        for (const auto& map : prepared_features) {
            writeFeatureMap3DToBag(bag,
                                   palp_trajectory_planning::trajectory_planner::toROSMsg(map),
                                   "prepared_feature_map");
        }

        for (const auto& map : co_visible_features_best_full_body_trajectories) {
            writeFeatureMap3DToBag(bag,
                                   palp_trajectory_planning::trajectory_planner::toROSMsg(map),
                                   "co_visible_feature_map");
        }

        bag.close();
    }
}