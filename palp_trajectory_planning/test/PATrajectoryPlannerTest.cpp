//
// Created by fisc_m7 on 11/18/22.
//

#include <palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>
#include <helpers_test_write_data.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(PATrajectoryPlanner, PATrajectoryPlanner) {
    const std::string full_test_name = getFullTestOutputName("pa_trajectory_planner_test_");
    removeAll( full_test_name + "*");

    grid_map::GridMap grid_map = loadGridmap("test/data/grid_map_with_circular_obstacle_in_first_quadrant.bag");
    palp_trajectory_planning::costmap_2d::Costmap2D costmap_2d{grid_map, ros::Time()};
    auto local_planner_util = std::make_shared<LocalPlannerUtil>();
    local_planner_util->setCostMap(costmap_2d);

    auto pa_trajectory_planner_util = std::make_shared<PATrajectoryPlannerUtil>(
            std::shared_ptr<FeatureMap3D>(), getDefaultCameraInfo(), getDefaultTransformRobotFrameToTCPBaseFrame());

    PATrajectoryPlanner pa_trajectory_planner(pa_trajectory_planner_util, local_planner_util);

    PATrajectoryPlannerConfig pa_trajectory_planner_config;
    populateDWAPlannerTestConfig(pa_trajectory_planner_config);
    populatePOITestConfig(pa_trajectory_planner_config);
    populateFullBodyTrajectoryGeneratorConfigForPAPlannerTest(pa_trajectory_planner_config);
    pa_trajectory_planner_config.prune_plan = true;
    pa_trajectory_planner.reconfigureRequest(pa_trajectory_planner_config);

    pa_trajectory_planner.setPOI(getPOIForCostFunctionTest());

    const std::vector<geometry_msgs::PoseStamped> global_plan = get8DirectionsPaths()[0].poses;
    pa_trajectory_planner.setPlanForNewGoal(global_plan);

    geometry_msgs::PoseStamped global_pose = getPoseStampedAtOrigin();
    const std::vector<geometry_msgs::Point> footprint = getDefaultFootprint();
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

    double min_cost = std::numeric_limits<double>::infinity();
    std::size_t min_cost_i;
    for (auto i : boost::irange(0, static_cast<int>(all_explored->size()))) {
        double cost = all_explored->at(i).getCost();

        // trajectories 0 and 1 collide with the obstacle
        if (i == 0 || i == 1) {
            EXPECT_LE(cost, 0.0);
        } else {
            EXPECT_GE(cost, 0.0);

            if (cost < min_cost) {
                min_cost = cost;
                min_cost_i = i;
            }
        }
    }
    // from feasible trajectories, trajectory 2 (straight to the goal, looking towards POI) has the smallest cost
    EXPECT_EQ(min_cost_i, 5);

    for (auto i : boost::irange(0, static_cast<int>(all_explored->size()))) {
        const std::string filename = full_test_name + "trajectories_" + std::to_string(i);
        writeFullBodyTrajectoryToBag(all_explored->at(i), filename);
    }
}
