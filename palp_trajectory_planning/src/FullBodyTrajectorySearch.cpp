//
// Created by fisc_m7 on 1/25/23.
//

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectorySearch.h"

// ROS
#include "ros/console.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

double FullBodyTrajectorySearch::scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory,
                                                         double best_full_body_trajectory_cost) {
    for (const auto& cost_function : cost_functions_) {
        if (cost_function->getScale() <= 0) {
            continue;
        }

        double cost_by_cost_function = cost_function->scoreFullBodyTrajectory(full_body_trajectory);

        // we return early, if the cost function signals an invalid trajectory
        if (cost_by_cost_function < 0) {
            ROS_DEBUG_STREAM("Trajectory discarded by cost function " << cost_function->getName());
            return -1;
        }

        // we return early, if the accumulated costs so far are already larger than the best cost yet
        if (best_full_body_trajectory_cost > 0 && best_full_body_trajectory_cost < full_body_trajectory.getCost()) {
            return full_body_trajectory.getCost();
        }
    }

    return full_body_trajectory.getCost();
}

bool FullBodyTrajectorySearch::findBestFullBodyTrajectory(
        FullBodyTrajectory& full_body_trajectory, std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored) {
    bool success = false;
    FullBodyTrajectory best_full_body_trajectory;

    for (auto& generator : generators_) {
        while (generator->hasMoreTrajectories()) {
            FullBodyTrajectory loop_trajectory;
            generator->nextTrajectory(loop_trajectory);

            const double loop_cost = scoreFullBodyTrajectory(loop_trajectory);
            if (all_explored != nullptr) {
                all_explored->push_back(loop_trajectory);
            }

            if (loop_cost < 0) {
                continue;
            }

            if (best_full_body_trajectory.getCost() < 0 ||
                loop_trajectory.getCost() < best_full_body_trajectory.getCost()) {
                success = true;
                best_full_body_trajectory = loop_trajectory;
            }
        }
    }

    if (success) {
        full_body_trajectory = best_full_body_trajectory;
    }

    return success;
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
