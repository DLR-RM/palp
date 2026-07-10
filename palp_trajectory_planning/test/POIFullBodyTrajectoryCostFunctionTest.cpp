//
// Created by fisc_m7 on 1/11/22.
//

#include <palp_trajectory_planning/trajectory_planner/POIFullBodyTrajectoryCostFunction.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(FullBodyTrajectoryCostFunction, POIFullBodyTrajectoryCostFunction) {
    const std::string full_test_name = getFullTestOutputName("poi_cost_function_test_");
    removeAll( full_test_name + "*");

    POIFullBodyTrajectoryCostFunction POI_cost(getDefaultTransformRobotFrameToTCPBaseFrame());

    geometry_msgs::PoseStamped POI_in_local_frame = getPOIForCostFunctionTest();
    POI_cost.prepare(POI_in_local_frame);

    PanTiltConfig config;
    populatePOITestConfig(config);
    POI_cost.reconfigureRequest(config);

    double min_cost = std::numeric_limits<double>::infinity();
    std::size_t min_cost_i_traj;
    std::vector<double> all_explored{};
    std::vector<FullBodyTrajectory> full_body_trajectories = get5ViewingDirectionsFullBodyTrajectories();
    for(std::size_t i_traj = 0; i_traj < full_body_trajectories.size(); ++i_traj) {
        FullBodyTrajectory& full_body_trajectory = full_body_trajectories[i_traj];
        double cost = POI_cost.scoreFullBodyTrajectory(full_body_trajectory);
        EXPECT_GE(cost, 0.0);

        if (cost < min_cost) {
            min_cost = cost;
            min_cost_i_traj = i_traj;
        }
        all_explored.push_back(cost);
    }

    // full body trajectory 1 (-45 degrees in pan) should face the most towards the POI.
    EXPECT_EQ(1, min_cost_i_traj);

    YAML::Node costs;
    for (auto i : boost::irange(0, static_cast<int>(all_explored.size()))) {
        costs[std::to_string(i)] = all_explored.at(i);
    }
    std::ofstream outfile(full_test_name + "trajectories_costs.yaml");
    outfile << costs;
}
