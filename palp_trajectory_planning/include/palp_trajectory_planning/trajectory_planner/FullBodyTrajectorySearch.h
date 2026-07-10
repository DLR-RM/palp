//
// Created by fisc_m7 on 1/25/23.
//

#pragma once

// std
#include <vector>

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryGenerator.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryCostFunction.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class FullBodyTrajectorySearch {
public:
    FullBodyTrajectorySearch() = default;

    ~FullBodyTrajectorySearch() = default;

    FullBodyTrajectorySearch(std::vector<std::shared_ptr<FullBodyTrajectoryGenerator>> generators,
                             std::vector<std::shared_ptr<FullBodyTrajectoryCostFunction>> cost_functions) :
                             generators_(generators), cost_functions_(cost_functions) {};

    /**
     * @brief returns the cost of the full body trajectory
     *
     * @param full_body_trajectory
     * @param best_full_body_trajectory_cost if set to positive value, scoring a trajectory stops when exceeding this
     * @return cost over evaluated cost functions
     */
    double scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory,
                                   double best_full_body_trajectory_cost=-1);

   /**
    * @brief searches for lowest cost full body trajectory over all generators and cost functions
    *
    * @param full_body_trajectory
    * @param all_explored
    * @return returns true if found feasible full body trajectory
    */
    bool findBestFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory,
                                    std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored = nullptr);


private:
    std::vector<std::shared_ptr<FullBodyTrajectoryGenerator>> generators_;
    std::vector<std::shared_ptr<FullBodyTrajectoryCostFunction>> cost_functions_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning