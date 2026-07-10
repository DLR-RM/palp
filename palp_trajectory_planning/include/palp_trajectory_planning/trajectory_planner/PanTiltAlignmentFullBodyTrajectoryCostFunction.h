//
// Created by fisc_m7 on 1/23/24.
//

#pragma once

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryCostFunction.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class PanTiltAlignmentFullBodyTrajectoryCostFunction
 */
class PanTiltAlignmentFullBodyTrajectoryCostFunction : public FullBodyTrajectoryCostFunction {
public:
  PanTiltAlignmentFullBodyTrajectoryCostFunction() = default;

  std::string getName() const override {
      return "PanTiltAlignmentFullBodyTrajectoryCostFunction";
  };

  ~PanTiltAlignmentFullBodyTrajectoryCostFunction() override = default;

  void reconfigureRequest(const PanTiltConfig& config) {
      config_ = config;
      setScale(config_.pan_tilt_alignment_bias);
  }

  /**
   * @brief Scores the full body trajectory
   * @param traj full body trajectory provided in the same frame (local map) as the POI
   * @return
   */
  double scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const override {
      if (getScale() == 0) {
          return 0;
      }

      double cost = 0;
      for (size_t i = 0; i < full_body_trajectory.getSize(); ++i) {
          trajectory_msgs::JointTrajectoryPoint joint_trajectory_point;
          full_body_trajectory.getPoint(i, joint_trajectory_point);
          const double pan_angle = joint_trajectory_point.positions.at(3);
          const double tilt_angle = joint_trajectory_point.positions.at(4);

          const double body_velocity_x = joint_trajectory_point.velocities.at(0);
          const double body_velocity_y = joint_trajectory_point.velocities.at(1);
          const double yaw_angle_body_velocities =
                  angles::normalize_angle(atan2(body_velocity_y, body_velocity_x));

          cost += config_.pan_alignment_critic < 0 ? 0.0 :
                  std::pow((yaw_angle_body_velocities - pan_angle) / config_.pan_alignment_critic,
                           config_.pan_tilt_alignment_k);
          cost += config_.tilt_alignment_critic < 0 ? 0.0 :
                  std::pow((config_.tilt_default - tilt_angle) / config_.tilt_alignment_critic,
                           config_.pan_tilt_alignment_k);
      }
      cost *= 1.0 / static_cast<double>(full_body_trajectory.getSize());

      const double scaled_cost = getScale() * cost;
      full_body_trajectory.addPerceptionCost(scaled_cost);

      return full_body_trajectory.repect_perception_cost_for_planning ? scaled_cost : 0.0;
  };

private:
  PanTiltConfig config_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
