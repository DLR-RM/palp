//
// Created by fisc_m7 on 1/31/23.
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
 * @class PanTiltMaxAnglesFullBodyTrajectoryCostFunction
 */
class PanTiltMaxAnglesFullBodyTrajectoryCostFunction : public FullBodyTrajectoryCostFunction {
public:
  PanTiltMaxAnglesFullBodyTrajectoryCostFunction() = default;

  std::string getName() const override {
      return "PanTiltMaxAnglesFullBodyTrajectoryCostFunction";
  };

  ~PanTiltMaxAnglesFullBodyTrajectoryCostFunction() override = default;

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

      if (pan_angle > config_.pan_max || pan_angle < -1 * config_.pan_max ||
          tilt_angle > config_.tilt_max || tilt_angle < config_.tilt_min) {
          full_body_trajectory.addMotionCost(-1.0);
          return -1.0;
      } else
      {
          // no need to add any cost here, we only mark invalid trajectories
          return 0.0;
      }
  };

private:
  PanTiltConfig config_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
