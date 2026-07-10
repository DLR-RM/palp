//
// Created by fisc_m7 on 03/04/23.
//

#pragma once

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryCostFunction.h"

// ROS
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/TransformStamped.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class SuppressPanTiltMotionFullBodyTrajectoryCostFunction
 */ 
class SuppressPanTiltMotionFullBodyTrajectoryCostFunction : public FullBodyTrajectoryCostFunction {
public:
  SuppressPanTiltMotionFullBodyTrajectoryCostFunction() = default;

  std::string getName() const override {
      return "SuppressPanTiltMotionFullBodyTrajectoryCostFunction";
  };

  ~SuppressPanTiltMotionFullBodyTrajectoryCostFunction() override = default;

  void reconfigureRequest(const PanTiltConfig& config) {
      config_ = config;
  }

  /**
   * @brief Scores the full body trajectory
   * @param traj full body trajectory provided in the same frame (local map) as the POI
   * @return
   */
  double scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const override {
      trajectory_msgs::JointTrajectoryPoint robot_at_end_of_trajectory_in_local_frame_as_trajectory_point;
      full_body_trajectory.getEndpoint(robot_at_end_of_trajectory_in_local_frame_as_trajectory_point);

      double pan_angle = robot_at_end_of_trajectory_in_local_frame_as_trajectory_point.positions.at(3);
      double tilt_angle = robot_at_end_of_trajectory_in_local_frame_as_trajectory_point.positions.at(4);

      if (config_.suppress_pan_tilt_motion &&
            (!approximatelyEqual(pan_angle, config_.pan_default, std::pow(10, -4)) ||
             !approximatelyEqual(tilt_angle, config_.tilt_default, std::pow(10, -4)))) {
          // we don't add full_body_trajectory.addPerceptionCost(0.0) since we only want to invalidate this
          // trajectory for further search, but we want to maintain the cost stored in it.
          return -1.0;
      } else {
          return 0.0;
      }
  };

private:
   static bool approximatelyEqual(double a, double b, double epsilon) {
       return fabs(a - b) <= ( (fabs(a) < fabs(b) ? fabs(b) : fabs(a)) * epsilon);
   }

  PanTiltConfig config_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
