//
// Created by fisc_m7 on 1/11/22.
//

#include <palp_trajectory_planning/trajectory_planner/CoVisibilityFullBodyTrajectoryCostFunction.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(FullBodyTrajectoryCostFunction, CoVisibilityFullBodyTrajectoryCostFunction) {
    const std::string full_test_name = getFullTestOutputName("co_visibility_trajectory_cost_function_test_");
    removeAll( full_test_name + "*");

    std::shared_ptr<FeatureMap3D> feature_map_3d =
            std::make_shared<VectorizedFeatureMap3D>(
                    getLshapedFeatureMap3D(getDefaultCameraInfo(), getDefaultTransformRobotFrameToTCPBaseFrame()));
    CoVisibilityFullBodyTrajectoryCostFunction co_visibility_cost{feature_map_3d};

    FeatureMap3DConfig feature_map_3D_config;
    populateFeatureMap3DTestConfig(feature_map_3D_config);
    feature_map_3d->reconfigureRequest(feature_map_3D_config);

    Feature3DVector features;
    feature_map_3d->getFeatures(features);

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
