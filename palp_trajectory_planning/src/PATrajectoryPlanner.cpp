//
// Created by fisc_m7 on 1/3/23.
//

#include "palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

PATrajectoryPlanner::PATrajectoryPlanner(std::shared_ptr<PATrajectoryPlannerUtil> pa_trajectory_planner_util,
                                         std::shared_ptr<LocalPlannerUtil> dwa_planner_util) :
        pa_trajectory_planner_util_(pa_trajectory_planner_util),
        dwa_planner_(dwa_planner_util),
        pan_tilt_max_angles_cost_(std::make_shared<PanTiltMaxAnglesFullBodyTrajectoryCostFunction>()),
        pan_tilt_alignment_cost_(std::make_shared<PanTiltAlignmentFullBodyTrajectoryCostFunction>()),
        suppress_pan_tilt_motions_cost_(std::make_shared<SuppressPanTiltMotionFullBodyTrajectoryCostFunction>()),
        poi_cost_(std::make_shared<POIFullBodyTrajectoryCostFunction>(
                pa_trajectory_planner_util_->transform_robot_frame_to_tcp_base_frame_)),
        perception_path_tracking_cost_(std::make_shared<PerceptionPathTrackingFullBodyTrajectoryCostFunction>(
                pa_trajectory_planner_util_->transform_robot_frame_to_tcp_base_frame_)),
        co_visibility_cost_(std::make_shared<CoVisibilityFullBodyTrajectoryCostFunction>(
                pa_trajectory_planner_util_->featureMap3D_)),
        full_body_trajectory_cost_functions_({poi_cost_,
                                              perception_path_tracking_cost_,
                                              co_visibility_cost_,
                                              pan_tilt_max_angles_cost_,
                                              pan_tilt_alignment_cost_,
                                              suppress_pan_tilt_motions_cost_}) {}

bool populate_body_and_pan_tilt_commands(const FullBodyTrajectory& full_body_trajectory,
                                         Eigen::Vector3f& command_body_velocities,
                                         Eigen::Vector2f& command_pan_tilt_velocities) {
    // The 0th full body trajectory point is at the current full body position and extract the velocity at the initial
    // trajectory point.
    if (full_body_trajectory.getSize() < 1) {
        return false;
    }

    trajectory_msgs::JointTrajectoryPoint full_body_trajectory_point;
    full_body_trajectory.getPoint(0, full_body_trajectory_point);

    command_body_velocities = Eigen::Vector3f {static_cast<float>(full_body_trajectory_point.velocities[0]),
                                               static_cast<float>(full_body_trajectory_point.velocities[1]),
                                               static_cast<float>(full_body_trajectory_point.velocities[2])};

    // hack for experiment on LRU, since controller does not take velocity commands, we command the position at
    // 1s ahead, where 1s is the replanning rate.
    full_body_trajectory.getPoint(2, full_body_trajectory_point);
    command_pan_tilt_velocities = Eigen::Vector2f {static_cast<float>(full_body_trajectory_point.positions[3]),
                                                   static_cast<float>(full_body_trajectory_point.positions[4])};

    return true;
}

bool PATrajectoryPlanner::findBestFullBodyTrajectory(const geometry_msgs::PoseStamped& global_pose,
                                                     const geometry_msgs::PoseStamped& global_vel,
                                                     const Eigen::Vector2f& pan_tilt_position,
                                                     const Eigen::Vector2f& pan_tilt_velocity,
                                                     Eigen::Vector3f& command_body_velocities,
                                                     Eigen::Vector2f& command_pan_tilt_velocities,
                                                     FullBodyTrajectory& best_full_body_trajectory,
                                                     std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored) {
    auto body_trajectories = std::make_shared<std::vector<Trajectory>>();
    geometry_msgs::PoseStamped never_used_return_value;
    dwa_planner_.findBestPath(global_pose, global_vel, never_used_return_value, body_trajectories);

    std::vector<std::shared_ptr<FullBodyTrajectoryGenerator>> full_body_trajectory_generators;
    full_body_trajectory_generators.reserve(body_trajectories->size());
    for (const auto& body_trajectory : *body_trajectories) {
        auto generator = std::make_shared<FullBodyTrajectoryGenerator>();
        generator->reconfigureRequest(full_body_trajectory_generator_config_);
        generator->initialise(body_trajectory, pan_tilt_position, pan_tilt_velocity);
        full_body_trajectory_generators.push_back(generator);
    }

    perception_path_tracking_cost_->prepare(global_pose);
    FullBodyTrajectorySearch full_body_trajectory_search(full_body_trajectory_generators,
                                                         full_body_trajectory_cost_functions_);

    bool success = full_body_trajectory_search.findBestFullBodyTrajectory(best_full_body_trajectory, all_explored);
    if (success) {
        return populate_body_and_pan_tilt_commands(best_full_body_trajectory,
                                                  command_body_velocities,
                                                  command_pan_tilt_velocities);
    } else {
        return false;
    }
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning