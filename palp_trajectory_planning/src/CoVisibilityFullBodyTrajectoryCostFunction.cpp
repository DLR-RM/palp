//
// Created by fisc_m7 on 3/24/23.
//

#include "palp_trajectory_planning/trajectory_planner/CoVisibilityFullBodyTrajectoryCostFunction.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

double CoVisibilityFullBodyTrajectoryCostFunction::scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const {
    if (getScale() == 0 || feature_map_3D_ == nullptr) {
        return 0;
    }

    if (feature_map_3D_ == nullptr) {
        return -1;
    }

    trajectory_msgs::JointTrajectoryPoint end_joint_trajectory_point;
    if (!full_body_trajectory.getEndpoint(end_joint_trajectory_point)) {
        return -1;
    }

    double visibile_features = feature_map_3D_->checkCoVisibleFeatures(end_joint_trajectory_point);

    const double cost = visibile_features >= config_.co_visibility_n_min_invalid ?
                getScale() * std::pow(config_.co_visibility_n_min / visibile_features, config_.co_visibility_k) : -1;

    full_body_trajectory.addPerceptionCost(cost);

    return full_body_trajectory.repect_perception_cost_for_planning ? cost : 0.0;
}

} // namespace palp_trajectory_planning
} // namespace trajectory_planning