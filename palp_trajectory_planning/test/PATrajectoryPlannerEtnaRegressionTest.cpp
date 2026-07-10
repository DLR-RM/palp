//
// Created by fisc_m7 on 11/18/22.
//

#include <palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h>

// gtest
#include <gtest/gtest.h>

// trajectory_planner
#include <palp_trajectory_planning/trajectory_planner/goal_functions.h>
#include <palp_trajectory_planning/trajectory_planner/msgs_helpers.h>

// test
#include <helpers_test_trajectory_planner.h>
#include <helpers_test_write_data.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(PATrajectoryPlanner, PATrajectoryPlannerEtnaRegression) {
    const std::string full_test_name = getFullTestOutputName("pa_trajectory_planner_etna_regression_test_");
    removeAll( full_test_name + "*");

    grid_map::GridMap full_grid_map;
    std::vector<geometry_msgs::PoseStamped> global_plan;
    getEtnaMapAndPlanInEtnaGridmap(full_grid_map, global_plan);

    // we align the robot with the path to start with
    geometry_msgs::PoseStamped global_pose;
    global_pose.pose = getGroundBasedRobotPose(global_plan[0].pose.position.x,
                                               global_plan[0].pose.position.y,
                                               0.785);

    bool success_get_submap;
    grid_map::GridMap grid_map_around_robot =
            full_grid_map.getSubmap({global_pose.pose.position.x, global_pose.pose.position.y},
                                    {5.0, 5.0},
                                    success_get_submap);
    EXPECT_TRUE(success_get_submap);

    palp_trajectory_planning::costmap_2d::Costmap2D costmap_2d{grid_map_around_robot, ros::Time()};
    auto local_planner_util = std::make_shared<LocalPlannerUtil>();
    local_planner_util->setCostMap(costmap_2d);

    auto pa_trajectory_planner_util = std::make_shared<PATrajectoryPlannerUtil>(
            std::shared_ptr<FeatureMap3D>(), getDefaultCameraInfo(), getDefaultTransformRobotFrameToTCPBaseFrame());

    PATrajectoryPlanner pa_trajectory_planner(pa_trajectory_planner_util, local_planner_util);

    PATrajectoryPlannerConfig pa_trajectory_planner_config;
    populateLRUDWAPlannerTestConfig(pa_trajectory_planner_config);
    populatePerceptionPathTrackingTestConfig(pa_trajectory_planner_config);
    populateLRUFullBodyTrajectoryGeneratorConfig(pa_trajectory_planner_config);
    pa_trajectory_planner_config.prune_plan = true;
    pa_trajectory_planner.reconfigureRequest(pa_trajectory_planner_config);

    pa_trajectory_planner.setPlanForNewGoal(global_plan);

    const std::vector<geometry_msgs::Point> footprint = getLRUFootprint();
    pa_trajectory_planner.updatePlanAndLocalCosts(global_pose, global_plan, footprint);

    const geometry_msgs::PoseStamped robot_vel = getPoseStampedAtOrigin();
    const Eigen::Vector2f pan_tilt_position = {0.0, -0.33};
    const Eigen::Vector2f pan_tilt_velocities = Eigen::Vector2f::Zero();

    Eigen::Vector3f command_body_velocities;
    Eigen::Vector2f command_pan_tilt_velocities;
    FullBodyTrajectory best_full_body_trajectory;
    auto all_explored = std::make_shared<std::vector<FullBodyTrajectory>>();
    bool success = pa_trajectory_planner.findBestFullBodyTrajectory(global_pose,
                                                                    robot_vel,
                                                                    pan_tilt_position,
                                                                    pan_tilt_velocities,
                                                                    command_body_velocities,
                                                                    command_pan_tilt_velocities,
                                                                    best_full_body_trajectory,
                                                                    all_explored);

    EXPECT_TRUE(success);

    writeSubmapToPfm(full_grid_map, grid_map_around_robot,
                     full_test_name + "aggregated_cost_map.pfm");

    // these blocks are only needed for visualization, thus we scope their content
    {
        geometry_msgs::PoseStamped POI_along_path_pfm_indexed =
                gridmapPositionToPfmIndexed(full_grid_map, pa_trajectory_planner.getPerceptionTrackedPose());
        writePOIToBag(POI_along_path_pfm_indexed, full_test_name + "POI");
    }

    std::vector<FullBodyTrajectory> all_explored_pfm_indexed;
    for (auto& full_body_trajectory : *all_explored) {
        all_explored_pfm_indexed.push_back(gridmapPositionToPfmIndexed(full_grid_map, full_body_trajectory));
    }

    for (auto i : boost::irange(0, static_cast<int>(all_explored_pfm_indexed.size()))) {
        const std::string filename = full_test_name + "trajectories_"  + std::to_string(i);
        writeFullBodyTrajectoryToBag(all_explored_pfm_indexed[i], filename);
    }
}
