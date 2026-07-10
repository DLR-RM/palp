//
// Created by fisc_m7 on 9/9/22.
//

#include <palp_trajectory_planning/trajectory_planner/obstacle_cost_function.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(TrajectoryCostFunction, ObstacleCostFunction) {
    grid_map::GridMap grid_map = loadGridmap("test/data/grid_map_with_circular_obstacle_in_first_quadrant.bag");
    auto costmap_2d = std::make_shared<palp_trajectory_planning::costmap_2d::Costmap2D>(grid_map, ros::Time());

    ObstacleCostFunction obstacle_cost(costmap_2d);

    //We set scaling_speed to infinity to suppress scaling during this testing
    obstacle_cost.setParams(0.0, 0.0, std::numeric_limits<double>::infinity(), 2.0, 1.0);
    obstacle_cost.setFootprint(getDefaultFootprint());

    const std::vector<Trajectory> trajectories = get8DirectionsTrajectories();
    for(std::size_t i = 0; i < trajectories.size(); ++i) {
        const Trajectory& trajectory = trajectories[i];
        double cost = obstacle_cost.scoreTrajectory(trajectory);
        if (i == 7) {
            EXPECT_LT(cost, 0.0);
        } else {
            EXPECT_GE(cost, 0.0);
        }
    }
}
