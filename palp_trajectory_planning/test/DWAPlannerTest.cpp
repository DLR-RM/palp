//
// Created by fisc_m7 on 11/18/22.
//

#include <palp_trajectory_planning/trajectory_planner/DWAPlanner.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>
#include <helpers_test_write_data.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(DWAPlanner, DWAPlanner) {
    const std::string full_test_name = getFullTestOutputName("dwa_planner_test_");
    removeAll( full_test_name + "*");

    grid_map::GridMap grid_map = loadGridmap("test/data/grid_map_with_circular_obstacle_in_first_quadrant.bag");
    palp_trajectory_planning::costmap_2d::Costmap2D costmap_2d{grid_map, ros::Time()};
    auto local_planner_util = std::make_shared<LocalPlannerUtil>();
    local_planner_util->setCostMap(costmap_2d);

    DWAPlanner dwa_planner(local_planner_util);

    DWAPlannerConfig dwa_planner_config;
    populateDWAPlannerTestConfig(dwa_planner_config);
    dwa_planner.reconfigureRequest(dwa_planner_config);

    TrajectoryGeneratorConfig trajectory_generator_config;
    populateTrajectoryGeneratorConfig(dwa_planner_config, trajectory_generator_config);
    const bool prune_plan = true;
    local_planner_util->reconfigureRequest(trajectory_generator_config, prune_plan);

    const std::vector<geometry_msgs::PoseStamped> global_plan = get8DirectionsPaths()[0].poses;
    dwa_planner.setPlanForNewGoal(global_plan);

    geometry_msgs::PoseStamped global_pose = getPoseStampedAtOrigin();
    const std::vector<geometry_msgs::Point> footprint = getDefaultFootprint();
    dwa_planner.updatePlanAndLocalCosts(global_pose, global_plan, footprint);

    const geometry_msgs::PoseStamped robot_vel = getPoseStampedAtOrigin();

    geometry_msgs::PoseStamped drive_cmds;
    auto all_explored = std::make_shared<std::vector<Trajectory>>();
    Trajectory best_trajectory = dwa_planner.findBestPath(global_pose, robot_vel, drive_cmds, all_explored);

    double min_cost = std::numeric_limits<double>::infinity();
    std::size_t min_cost_i;
    for (auto i : boost::irange(0, static_cast<int>(all_explored->size()))) {
        double cost = all_explored->at(i).cost_;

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
    // from feasible trajectories, trajectory 2 (straight to the goal) has the smallest cost
    EXPECT_EQ(min_cost_i, 2);

    for (auto i : boost::irange(0, static_cast<int>(all_explored->size()))) {
        const std::string filename = full_test_name + "trajectories_" + std::to_string(i);
        writeTrajectoryToBag(all_explored->at(i), filename);
    }
}
