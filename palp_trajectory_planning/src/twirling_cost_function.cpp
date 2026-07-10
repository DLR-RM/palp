/*
 * twirling_cost_function.cpp
 *
 *  Created on: Apr 20, 2016
 *      Author: Morgan Quigley
 */

#include <palp_trajectory_planning/trajectory_planner/twirling_cost_function.h>

#include <cmath>

namespace palp_trajectory_planning {
namespace trajectory_planner {

double TwirlingCostFunction::scoreTrajectory(const Trajectory &traj) {
  return fabs(traj.thetav_);  // add cost for making the robot spin
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
