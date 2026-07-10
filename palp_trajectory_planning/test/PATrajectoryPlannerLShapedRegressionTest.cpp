//
// Created by fisc_m7 on 11/18/22.
//

#include <palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h>

// gtest
#include <gtest/gtest.h>

// test
#include <helpers_test_trajectory_planner.h>
#include <helpers_test_pa_trajectory_planner.h>

using namespace palp_trajectory_planning::trajectory_planner;
using namespace test_trajectory_planner;

TEST(PATrajectoryPlanner, PATrajectoryPlannerLShapedRegressionTest) {
    const std::string results_bag_filename = "pa_trajectory_planner_L_shaped_regression_test.bag";

    std::shared_ptr<FeatureMap3D> feature_map_3d =
            std::make_shared<VectorizedFeatureMap3D>(
                    getLshapedFeatureMap3D(getDefaultCameraInfo(), getDefaultTransformRobotFrameToTCPBaseFrame()));
    FeatureMap3DConfig feature_map_3D_config;
    populateLShapedFeatureMap3DTestConfig(feature_map_3D_config);
    feature_map_3d->reconfigureRequest(feature_map_3D_config);

    runLShapedRegressionTest(feature_map_3d, results_bag_filename);
}
