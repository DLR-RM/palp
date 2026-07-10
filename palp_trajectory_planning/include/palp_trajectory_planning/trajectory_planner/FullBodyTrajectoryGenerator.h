//
// Created by fisc_m7 on 1/17/23.
//

#pragma once

#include <memory>
#include <vector>

#include "Eigen/Core"

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/trajectory.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class FullBodyTrajectoryGenerator {
public:
    FullBodyTrajectoryGenerator() = default;

    void initialise(const Trajectory& body_trajectory,
                    const Eigen::Vector2f& pan_tilt_position,
                    const Eigen::Vector2f& pan_tilt_velocity);

    /**
     * Whether this generator can create more trajectories
     */
    bool hasMoreTrajectories() {
        return !sample_pan_tilt_velocities_.empty();
    }

    /**
     * Whether this generator can create more trajectories
     */
    bool nextTrajectory(FullBodyTrajectory& full_body_trajectory);

    void reconfigureRequest(const FullBodyTrajectoryGeneratorConfig& config)
    {
        config_ = config;
    }

private:
    bool generateTrajectory(const Eigen::Vector2f& pan_tilt_position,
                            const Eigen::Vector2f& pan_tilt_velocity,
                            FullBodyTrajectory& full_body_trajectory);

    double computePanMaxVelocityConstraint(const double& current_angle,
                                           const double& current_velocity);

    double computePanMinVelocityConstraint(const double& current_angle,
                                           const double& current_velocity);

    double computeTiltMaxVelocityConstraint(const double& current_angle,
                                            const double& current_velocity);

    double computeTiltMinVelocityConstraint(const double& current_angle,
                                            const double& current_velocity);

    void computeMaxVelocityConstraints(const double& current_angle,
                                       const double& current_velocity,
                                       const double& max_angle,
                                       const double& max_velocity,
                                       const double& max_acceleration,
                                       double& max_position_constraint,
                                       double& max_velocity_constraint,
                                       double& max_acceleration_constraint);

    void computeMinVelocityConstraints(const double& current_angle,
                                       const double& current_velocity,
                                       const double& min_angle,
                                       const double& min_velocity,
                                       const double& min_acceleration,
                                       double& min_position_constraint,
                                       double& min_velocity_constraint,
                                       double& min_acceleration_constraint);

    static Eigen::Vector2f computeNewPositions(const Eigen::Vector2f& pan_tilt_position,
                                               const Eigen::Vector2f& pan_tilt_velocity,
                                               double dt);

    Trajectory body_trajectory_;
    Eigen::Vector2f pan_tilt_position_;
    FullBodyTrajectoryGeneratorConfig config_;

    std::vector<Eigen::Vector2f> sample_pan_tilt_velocities_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
