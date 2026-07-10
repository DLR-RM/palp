//
// Created by fisc_m7 on 1/5/23.
//

#include <palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h>

// Boost
#include "boost/range/irange.hpp"

namespace palp_trajectory_planning {
namespace trajectory_planner {

FullBodyTrajectory::FullBodyTrajectory(const Trajectory& body_trajectory,
                                       const bool& repect_perception_cost_for_planning) :
                                       time_delta_(body_trajectory.time_delta_),
                                       repect_perception_cost_for_planning(repect_perception_cost_for_planning) {
    joint_trajectory_.joint_names = full_body_trajectory::getJointNames();

    joint_trajectory_.points.reserve(body_trajectory.getPointsSize());
    for (auto i : boost::irange(0, static_cast<int>(body_trajectory.getPointsSize()))) {
        double x, y, theta;
        body_trajectory.getPoint(i, x, y, theta);

        auto trajectory_point = full_body_trajectory::populateJointTrajectoryPoint(
                {x, y, theta, 0.0, 0.0},
                {body_trajectory.xv_, body_trajectory.yv_, body_trajectory.thetav_, 0.0, 0.0},
                {0.0, 0.0, 0.0, 0.0, 0.0},
                body_trajectory.cost_,
                0.0,
                i * time_delta_);

        joint_trajectory_.points.emplace_back(trajectory_point);
    }
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
