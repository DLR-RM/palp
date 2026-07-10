//
// Created by fisc_m7 on 1/9/23.
//

#pragma once

#include <palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class FullBodyTrajectoryCostFunction
 * @brief Provides an interface for critics of full body trajectories
 */
class FullBodyTrajectoryCostFunction {
public:
  /**
   * return a score for trajectory and adds the score to the cost of the trajectory
   */
  virtual double scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const = 0;

  double getScale() const {
    return scale_;
  }

  void setScale(double scale) {
    scale_ = scale;
  }

  virtual std::string getName() const = 0;

  virtual ~FullBodyTrajectoryCostFunction() = default;

protected:
    FullBodyTrajectoryCostFunction(double scale = 1.0): scale_(scale) {}

private:
  double scale_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
