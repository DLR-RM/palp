//
// Created by fisc_m7 on 10/18/22.
//

#include <palp_trajectory_planning/trajectory_planner/map_grid_cost_function.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>

// palp_trajectory_planning
#include <palp_trajectory_planning/trajectory_planner/msgs_helpers.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(TrajectoryCostFunction, GoalCostFunction) {
    grid_map::GridMap grid_map = loadGridmap("test/data/grid_map_without_obstacles.bag");
    auto costmap_2d = std::make_shared<palp_trajectory_planning::costmap_2d::Costmap2D>(grid_map, ros::Time());

    MapGridCostFunction goal_cost(costmap_2d, MapGridCostFunction::MapGridCostFunctionType::kGoalCost, 0.0, 0.0, true);
    // the map is clear, and we don't test for collision here
    goal_cost.setStopOnFailure(false);

    const auto paths = get8DirectionsPaths();
    const std::vector<Trajectory> trajectories = get8DirectionsTrajectories();
    EXPECT_EQ(paths.size(), trajectories.size());

    for(std::size_t i_path = 0; i_path < paths.size(); ++i_path) {
        goal_cost.setTargetPoses(paths[i_path].poses);
        EXPECT_TRUE(goal_cost.prepare());

        double min_cost = std::numeric_limits<double>::infinity();
        std::size_t min_cost_i_traj;
        for(std::size_t i_traj = 0; i_traj < trajectories.size(); ++i_traj) {
            double cost = goal_cost.scoreTrajectory(trajectories[i_traj]);
            EXPECT_GE(cost, 0.0);

            if (cost < min_cost) {
                min_cost = cost;
                min_cost_i_traj = i_traj;
            }
        }

        // for each path, the trajectory with the same iterator should have the smallest cost
        EXPECT_EQ(i_path, min_cost_i_traj);
    }
}
