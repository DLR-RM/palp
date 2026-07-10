//
// Created by fisc_m7 on 1/17/23.
//

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryGenerator.h"

// Boost
#include "boost/range/irange.hpp"

// trajectory_planer
#include "palp_trajectory_planning/trajectory_planner/velocity_iterator.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

void FullBodyTrajectoryGenerator::initialise(const Trajectory& body_trajectory,
                                             const Eigen::Vector2f& pan_tilt_position,
                                             const Eigen::Vector2f& pan_tilt_velocity) {
    sample_pan_tilt_velocities_.clear();

    body_trajectory_ = body_trajectory;
    pan_tilt_position_ = pan_tilt_position;

    // if we were asked for no samples in any direction, we will not provide any.
    if (config_.pan_vel_samples <= 0 || config_.tilt_vel_samples <= 0) {
        sample_pan_tilt_velocities_.emplace_back(Eigen::Vector2f::Zero());

        return;
    }

    // if the body trajectory is infeasible, we generate a single full body trajectory with the current state
    // this is used for debugging (visualization of infeasible trajectories)
    if (body_trajectory_.cost_ < 0) {
        sample_pan_tilt_velocities_.emplace_back(pan_tilt_velocity);

        return;
    }

    //compute the feasible velocity space based on the rate at which we run
    Eigen::Vector2f max_vel = Eigen::Vector2f::Zero();
    Eigen::Vector2f min_vel = Eigen::Vector2f::Zero();

    // if we were asked for exactly 1 sample, we will set a zero velocity as sample.
    // In practice, if having only a single sample, the pan tilt velocity should always be 0
    // (otherwise its constant and keeps rotating).
    if (config_.pan_vel_samples == 1) {
        max_vel[0] = 0.0;
        min_vel[0] = 0.0;
    } else {
        max_vel[0] = static_cast<float>(computePanMaxVelocityConstraint(pan_tilt_position[0], pan_tilt_velocity[0]));
        min_vel[0] = static_cast<float>(computePanMinVelocityConstraint(pan_tilt_position[0], pan_tilt_velocity[0]));
    }

    if (config_.tilt_vel_samples == 1) {
        max_vel[1] = 0.0;
        min_vel[1] = 0.0;
    } else {
        max_vel[1] = static_cast<float>(computeTiltMaxVelocityConstraint(pan_tilt_position[1], pan_tilt_velocity[1]));
        min_vel[1] = static_cast<float>(computeTiltMinVelocityConstraint(pan_tilt_position[1], pan_tilt_velocity[1]));
    }

    Eigen::Vector2f pan_tilt_velocity_samples = Eigen::Vector2f::Zero();
    VelocityIterator pan_iterator(min_vel[0], max_vel[0], config_.pan_vel_samples,
                                  config_.insert_zero_velocity_sample);
    VelocityIterator tilt_iterator(min_vel[1], max_vel[1], config_.tilt_vel_samples,
                                   config_.insert_zero_velocity_sample);
    for(; !pan_iterator.isFinished(); pan_iterator++) {
        pan_tilt_velocity_samples[0] = static_cast<float>(pan_iterator.getVelocity());
        for(; !tilt_iterator.isFinished(); tilt_iterator++) {
            pan_tilt_velocity_samples[1] = static_cast<float>(tilt_iterator.getVelocity());
            sample_pan_tilt_velocities_.push_back(pan_tilt_velocity_samples);
        }
        tilt_iterator.reset();
    }
}

bool FullBodyTrajectoryGenerator::nextTrajectory(FullBodyTrajectory& full_body_trajectory) {
    if (!hasMoreTrajectories()) {
        return false;
    }

    Eigen::Vector2f sample_pan_tilt_velocity = sample_pan_tilt_velocities_.back();
    sample_pan_tilt_velocities_.pop_back();

    return generateTrajectory(pan_tilt_position_, sample_pan_tilt_velocity, full_body_trajectory);
}

bool FullBodyTrajectoryGenerator::generateTrajectory(const Eigen::Vector2f& pan_tilt_position,
                                                     const Eigen::Vector2f& pan_tilt_velocity,
                                                     FullBodyTrajectory& full_body_trajectory) {
    full_body_trajectory = FullBodyTrajectory(body_trajectory_, config_.repect_perception_cost_for_planning);

    if (full_body_trajectory.getPointsSize() < 0) {
        return false;
    }

    auto loop_pan_tilt_position = pan_tilt_position;
    for (auto i : boost::irange(0, static_cast<int>(full_body_trajectory.getPointsSize()))) {
        trajectory_msgs::JointTrajectoryPoint joint_trajectory_point;
        full_body_trajectory.getPoint(static_cast<size_t>(i), joint_trajectory_point);

        joint_trajectory_point.positions[3] = loop_pan_tilt_position[0];
        joint_trajectory_point.positions[4] = loop_pan_tilt_position[1];
        joint_trajectory_point.velocities[3] = pan_tilt_velocity[0];
        joint_trajectory_point.velocities[4] = pan_tilt_velocity[1];
        joint_trajectory_point.accelerations[3] = 0.0;
        joint_trajectory_point.accelerations[4] = 0.0;

        full_body_trajectory.setPoint(static_cast<size_t>(i), joint_trajectory_point);

        loop_pan_tilt_position = computeNewPositions(loop_pan_tilt_position,
                                                     pan_tilt_velocity,
                                                     full_body_trajectory.getTimeDelta());
    }

    return true;
}

double FullBodyTrajectoryGenerator::computePanMaxVelocityConstraint(const double& current_angle,
                                                                    const double& current_velocity) {
    double pan_max_position_constraint;
    double pan_max_velocity_constraint;
    double pan_max_acceleration_constraint;
    computeMaxVelocityConstraints(current_angle,
                                  current_velocity,
                                  config_.pan_max,
                                  config_.max_vel_pan,
                                  config_.acc_lim_pan,
                                  pan_max_position_constraint,
                                  pan_max_velocity_constraint,
                                  pan_max_acceleration_constraint);

    return std::min(pan_max_position_constraint, std::min(
                    pan_max_velocity_constraint,
                    pan_max_acceleration_constraint));
}

double FullBodyTrajectoryGenerator::computePanMinVelocityConstraint(const double& current_angle,
                                                                     const double& current_velocity) {


    double pan_min_position_constraint;
    double pan_min_velocity_constraint;
    double pan_min_acceleration_constraint;
    computeMinVelocityConstraints(current_angle,
                                  current_velocity,
                                  -1 * config_.pan_max,
                                  -1 * config_.max_vel_pan,
                                  config_.acc_lim_pan,
                                  pan_min_position_constraint,
                                  pan_min_velocity_constraint,
                                  pan_min_acceleration_constraint);

    return std::max(pan_min_position_constraint, std::max(
                    pan_min_velocity_constraint,
                    pan_min_acceleration_constraint));
}

double FullBodyTrajectoryGenerator::computeTiltMaxVelocityConstraint(const double& current_angle,
                                                                      const double& current_velocity) {


    double tilt_max_position_constraint;
    double tilt_max_velocity_constraint;
    double tilt_max_acceleration_constraint;
    computeMaxVelocityConstraints(current_angle,
                                  current_velocity,
                                  config_.tilt_max,
                                  config_.max_vel_tilt,
                                  config_.acc_lim_tilt,
                                  tilt_max_position_constraint,
                                  tilt_max_velocity_constraint,
                                  tilt_max_acceleration_constraint);

    return std::min(tilt_max_position_constraint, std::min(
                    tilt_max_velocity_constraint,
                    tilt_max_acceleration_constraint));
}

double FullBodyTrajectoryGenerator::computeTiltMinVelocityConstraint(const double& current_angle,
                                                                      const double& current_velocity) {
    double tilt_min_position_constraint;
    double tilt_min_velocity_constraint;
    double tilt_min_acceleration_constraint;
    computeMinVelocityConstraints(current_angle,
                                  current_velocity,
                                  config_.tilt_min,
                                  -1 * config_.max_vel_tilt,
                                  config_.acc_lim_tilt,
                                  tilt_min_position_constraint,
                                  tilt_min_velocity_constraint,
                                  tilt_min_acceleration_constraint);

    return std::max(tilt_min_position_constraint, std::max(
                    tilt_min_velocity_constraint,
                    tilt_min_acceleration_constraint));
}

void FullBodyTrajectoryGenerator::computeMaxVelocityConstraints(const double& current_angle,
                                                                const double& current_velocity,
                                                                const double& max_angle,
                                                                const double& max_velocity,
                                                                const double& max_acceleration,
                                                                double& max_position_constraint,
                                                                double& max_velocity_constraint,
                                                                double& max_acceleration_constraint) {
    const double trajectory_duration = body_trajectory_.getTrajectoryDuration();
    const double acceleration_duration = body_trajectory_.time_delta_;

    // The position constraint is conservative, since we can't guarantee that in sequential steps
    // maximum deceleration is chosen. Therefore, no acceleration term is included in position constraint.
    // However, since we are working on velocity constraints, this should be implicitly included.
    // TODO Add acceleration term to position constraint to have an optimal use of velocity range.
    max_position_constraint = (max_angle - current_angle) / trajectory_duration;

    max_velocity_constraint = max_velocity;

    // We only accelerate in the first time step (dwa)
    max_acceleration_constraint = current_velocity + max_acceleration * acceleration_duration;
}

void FullBodyTrajectoryGenerator::computeMinVelocityConstraints(const double& current_angle,
                                                                const double& current_velocity,
                                                                const double& min_angle,
                                                                const double& min_velocity,
                                                                const double& max_acceleration,
                                                                double& min_position_constraint,
                                                                double& min_velocity_constraint,
                                                                double& min_acceleration_constraint) {
    const double trajectory_duration = body_trajectory_.getTrajectoryDuration();
    const double acceleration_duration = body_trajectory_.time_delta_;

    // The position constraint is conservative, since we can't guarantee that in sequential steps
    // maximum acceleration is chosen. Therefore, no acceleration term is included in position constraint.
    // However, since we are working on velocity constraints, this should be implicitly included.
    // TODO Add acceleration term to position constraint to have an optimal use of velocity range.
    min_position_constraint = (min_angle - current_angle) / trajectory_duration;

    min_velocity_constraint = min_velocity;

    // We only accelerate in the first time step (dwa)
    min_acceleration_constraint = current_velocity - max_acceleration * acceleration_duration;
}

Eigen::Vector2f FullBodyTrajectoryGenerator::computeNewPositions(const Eigen::Vector2f& pan_tilt_position,
                                                                 const Eigen::Vector2f& pan_tilt_velocity,
                                                                 double dt) {
    Eigen::Vector2f new_pan_tilt_position = {pan_tilt_position[0] + pan_tilt_velocity[0] * dt,
                                             pan_tilt_position[1] + pan_tilt_velocity[1] * dt};
    return new_pan_tilt_position;
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
