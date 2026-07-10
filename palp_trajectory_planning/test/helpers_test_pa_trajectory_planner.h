//
// Created by fisc_m7 on 01/13/23.
//

#pragma once

// TrajectoryPlanner
#include <palp_trajectory_planning/trajectory_planner/FeatureMap3D.h>
#include <palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h>

using namespace palp_trajectory_planning::trajectory_planner;

namespace test_trajectory_planner {

void runLShapedRegressionTest(std::shared_ptr<FeatureMap3D> feature_map_3d,
                              const std::string& full_results_bag_filename);

}   // namespace test_trajectory_planner

