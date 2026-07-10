//
// Created by fisc_m7 on 1/25/23.
//

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectorySearch.h"

// gtest
#include <gtest/gtest.h>

// trajectory_planning
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryGenerator.h"
#include "palp_trajectory_planning/trajectory_planner/PanTiltMaxAnglesFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/POIFullBodyTrajectoryCostFunction.h"

// test
#include "helpers_test_trajectory_planner.h"
#include "helpers_test_write_data.h"

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;


TEST(FullBodyTrajectory, FullBodyTrajectorySearch) {
    const std::string full_test_name = getFullTestOutputName("full_body_trajectory_search_test_");
    removeAll( full_test_name + "*");

    std::vector<Trajectory> body_trajectories = {get8DirectionsTrajectories()[0], get8DirectionsTrajectories()[1]};
    FullBodyTrajectoryGeneratorConfig generator_config;
    populateFullBodyTrajectoryGeneratorTestConfig(generator_config);
    const Eigen::Vector2f pan_tilt_position = {0.0, -0.33};
    const Eigen::Vector2f pan_tilt_velocity = Eigen::Vector2f::Zero();

    std::vector<std::shared_ptr<FullBodyTrajectoryGenerator>> generators;
    for (const auto& body_trajectory : body_trajectories) {
        auto generator = std::make_shared<FullBodyTrajectoryGenerator>();
        generator->reconfigureRequest(generator_config);
        generator->initialise(body_trajectory, pan_tilt_position, pan_tilt_velocity);
        generators.push_back(generator);
    }

    auto POI_cost = std::make_shared<POIFullBodyTrajectoryCostFunction>(getDefaultTransformRobotFrameToTCPBaseFrame());
    geometry_msgs::PoseStamped POI_in_local_frame = getPOIForCostFunctionTest();
    POI_cost->prepare(POI_in_local_frame);
    PanTiltConfig pan_tilt_config;
    populatePOITestConfig(pan_tilt_config);
    POI_cost->reconfigureRequest(pan_tilt_config);

    auto pan_tilt_max_angles_cost = std::make_shared<PanTiltMaxAnglesFullBodyTrajectoryCostFunction>();
    pan_tilt_max_angles_cost->reconfigureRequest(pan_tilt_config);

    std::vector<std::shared_ptr<FullBodyTrajectoryCostFunction>> cost_functions;
    cost_functions.push_back(POI_cost);
    cost_functions.push_back(pan_tilt_max_angles_cost);

    FullBodyTrajectorySearch full_body_trajectory_search(generators, cost_functions);

    FullBodyTrajectory best_full_body_trajectory;
    auto all_explored = std::make_shared<std::vector<FullBodyTrajectory>>();
    bool success = full_body_trajectory_search.findBestFullBodyTrajectory(best_full_body_trajectory, all_explored);

    EXPECT_TRUE(success);

    EXPECT_EQ(all_explored->size(),
          body_trajectories.size() * generator_config.pan_vel_samples * generator_config.tilt_vel_samples);

    for (auto i : boost::irange(0, static_cast<int>(all_explored->size()))) {
        const std::string filename = full_test_name + "trajectories_" + std::to_string(i);
        writeFullBodyTrajectoryToBag(all_explored->at(i), filename);
    }
}