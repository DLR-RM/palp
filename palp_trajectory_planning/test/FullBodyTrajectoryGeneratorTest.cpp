//
// Created by fisc_m7 on 1/17/23.
//

#include <palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryGenerator.h>

// gtest
#include <gtest/gtest.h>

// test
#include "helpers_test_trajectory_planner.h"
#include "helpers_test_write_data.h"

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(FullBodyTrajectory, FullBodyTrajectoryGenerator) {
    const std::string full_test_name = getFullTestOutputName("full_body_trajectory_generator_test_");
    removeAll( full_test_name + "*");

    const auto body_trajectory = get8DirectionsTrajectories()[1];

    FullBodyTrajectoryGeneratorConfig config;
    populateFullBodyTrajectoryGeneratorTestConfig(config);

    const Eigen::Vector2f pan_tilt_position = {0.0, 0.0};
    const Eigen::Vector2f pan_tilt_velocity = {0.0, 0.0};

    FullBodyTrajectoryGenerator full_body_trajectory_generator;
    full_body_trajectory_generator.reconfigureRequest(config);
    full_body_trajectory_generator.initialise(body_trajectory, pan_tilt_position, pan_tilt_velocity);

    std::vector<FullBodyTrajectory> full_body_trajectories;
    while (full_body_trajectory_generator.hasMoreTrajectories()) {
        FullBodyTrajectory full_body_trajectory;
        bool success = full_body_trajectory_generator.nextTrajectory(full_body_trajectory);
        EXPECT_TRUE(success);

        full_body_trajectories.push_back(full_body_trajectory);
    }

    EXPECT_EQ(full_body_trajectories.size(), config.pan_vel_samples * config.tilt_vel_samples);

    for (auto i : boost::irange(0, static_cast<int>(full_body_trajectories.size()))) {
        const std::string filename =full_test_name +  "trajectories_" += std::to_string(i);
        writeFullBodyTrajectoryToBag(full_body_trajectories.at(i), filename);
    }
}