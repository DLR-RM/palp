//
// Created by fisc_m7 on 9/8/22.
//

#ifndef PALP_TRAJECTORY_PLANNING_TRAJECTORYPLANNERPARAMETERSANDCONFIG_H
#define PALP_TRAJECTORY_PLANNING_TRAJECTORYPLANNERPARAMETERSANDCONFIG_H

#include "palp_trajectory_planning/DWAPlannerConfig.h"
#include "palp_trajectory_planning/DWAPlannerParameters.h"
#include "palp_trajectory_planning/DWAPlannerROSConfig.h"
#include "palp_trajectory_planning/DWAPlannerROSParameters.h"
#include "palp_trajectory_planning/FullBodyPathVisualizerROSConfig.h"
#include "palp_trajectory_planning/FullBodyPathVisualizerROSParameters.h"
#include "palp_trajectory_planning/FullBodyTrajectoryGeneratorConfig.h"
#include "palp_trajectory_planning/FullBodyTrajectoryGeneratorParameters.h"
#include "palp_trajectory_planning/FullBodyTrajectoryVisualizerConfig.h"
#include "palp_trajectory_planning/FullBodyTrajectoryVisualizerParameters.h"
#include "palp_trajectory_planning/FeatureMap3DConfig.h"
#include "palp_trajectory_planning/FeatureMap3DParameters.h"
#include "palp_trajectory_planning/FeatureMap3DROSConfig.h"
#include "palp_trajectory_planning/FeatureMap3DROSParameters.h"
#include "palp_trajectory_planning/LatchedStopRotateControllerConfig.h"
#include "palp_trajectory_planning/LatchedStopRotateControllerParameters.h"
#include "palp_trajectory_planning/LocalPlannerUtilROSConfig.h"
#include "palp_trajectory_planning/LocalPlannerUtilROSParameters.h"
#include "palp_trajectory_planning/OdometryHelperROSConfig.h"
#include "palp_trajectory_planning/OdometryHelperROSParameters.h"
#include "palp_trajectory_planning/PanTiltConfig.h"
#include "palp_trajectory_planning/PanTiltParameters.h"
#include "palp_trajectory_planning/PATrajectoryPlannerConfig.h"
#include "palp_trajectory_planning/PATrajectoryPlannerParameters.h"
#include "palp_trajectory_planning/PATrajectoryPlannerROSConfig.h"
#include "palp_trajectory_planning/PATrajectoryPlannerROSParameters.h"
#include "palp_trajectory_planning/TrajectoryGeneratorConfig.h"
#include "palp_trajectory_planning/TrajectoryGeneratorParameters.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

using palp_trajectory_planning::DWAPlannerConfig;
using palp_trajectory_planning::DWAPlannerParameters;
using palp_trajectory_planning::DWAPlannerROSConfig;
using palp_trajectory_planning::DWAPlannerROSParameters;
using palp_trajectory_planning::FullBodyPathVisualizerROSConfig;
using palp_trajectory_planning::FullBodyPathVisualizerROSParameters;
using palp_trajectory_planning::FullBodyTrajectoryGeneratorConfig;
using palp_trajectory_planning::FullBodyTrajectoryGeneratorParameters;
using palp_trajectory_planning::FullBodyTrajectoryVisualizerConfig;
using palp_trajectory_planning::FullBodyTrajectoryVisualizerParameters;
using palp_trajectory_planning::FeatureMap3DConfig;
using palp_trajectory_planning::FeatureMap3DParameters;
using palp_trajectory_planning::FeatureMap3DROSConfig;
using palp_trajectory_planning::FeatureMap3DROSParameters;
using palp_trajectory_planning::LatchedStopRotateControllerConfig;
using palp_trajectory_planning::LatchedStopRotateControllerParameters;
using palp_trajectory_planning::LocalPlannerUtilROSConfig;
using palp_trajectory_planning::LocalPlannerUtilROSParameters;
using palp_trajectory_planning::OdometryHelperROSConfig;
using palp_trajectory_planning::OdometryHelperROSParameters;
using palp_trajectory_planning::PanTiltConfig;
using palp_trajectory_planning::PanTiltParameters;
using palp_trajectory_planning::PATrajectoryPlannerConfig;
using palp_trajectory_planning::PATrajectoryPlannerParameters;
using palp_trajectory_planning::PATrajectoryPlannerROSConfig;
using palp_trajectory_planning::PATrajectoryPlannerROSParameters;
using palp_trajectory_planning::TrajectoryGeneratorConfig;
using palp_trajectory_planning::TrajectoryGeneratorParameters;

template<class T, class U>
inline void populateTFLookupParams(const T& parent_config, U& child_config) {
    child_config.global_frame = parent_config.global_frame;
    child_config.robot_frame = parent_config.robot_frame;
    child_config.tcp_base_frame = parent_config.tcp_base_frame;
    child_config.tcp_frame = parent_config.tcp_frame;
    child_config.waitForTransform_timeout = parent_config.waitForTransform_timeout;
}

template<class T, class U>
inline void populateLocalPlannerUtilROSConfig(const T& parent_config, U& local_planner_util_ros_config) {
    local_planner_util_ros_config.xy_goal_tolerance = parent_config.xy_goal_tolerance;
    populateTFLookupParams(parent_config, local_planner_util_ros_config);
}

template<class T, class U>
inline void populateOdometryHelperROSConfig(const T& parent_config, U& odometry_helper_ros_config) {
    odometry_helper_ros_config.ignore_odometry = parent_config.ignore_odometry;
    odometry_helper_ros_config.odometry_lp_alpha = parent_config.odometry_lp_alpha;
    odometry_helper_ros_config.odometry_cutoff = parent_config.odometry_cutoff;
    odometry_helper_ros_config.delta_time = parent_config.delta_time;
    odometry_helper_ros_config.get_odometry_from_tf_lookup = parent_config.get_odometry_from_tf_lookup;
    odometry_helper_ros_config.odometry_from_tf_lookup_rate = parent_config.odometry_from_tf_lookup_rate;
    populateTFLookupParams(parent_config, odometry_helper_ros_config);
}

template<class T, class U>
inline void populateLatchedStopRotateControllerConfig(const T& parent_config,
                                                      U& latched_stop_rotate_controller_config) {
    latched_stop_rotate_controller_config.xy_goal_tolerance = parent_config.xy_goal_tolerance;
    latched_stop_rotate_controller_config.yaw_goal_tolerance = parent_config.yaw_goal_tolerance;
    latched_stop_rotate_controller_config.latch_xy_goal_tolerance = parent_config.latch_xy_goal_tolerance;
    latched_stop_rotate_controller_config.trans_stopped_vel = parent_config.trans_stopped_vel;
    latched_stop_rotate_controller_config.theta_stopped_vel = parent_config.theta_stopped_vel;
}

template<class T, class U>
void populateTrajectoryGeneratorConfig(const T& parent_config, U& trajectory_generator_config) {
    trajectory_generator_config.max_vel_trans = parent_config.max_vel_trans;
    trajectory_generator_config.min_vel_trans = parent_config.min_vel_trans;
    trajectory_generator_config.max_vel_x = parent_config.max_vel_x;
    trajectory_generator_config.min_vel_x = parent_config.min_vel_x;
    trajectory_generator_config.max_vel_y = parent_config.max_vel_y;
    trajectory_generator_config.min_vel_y = parent_config.min_vel_y;
    trajectory_generator_config.max_vel_theta = parent_config.max_vel_theta;
    trajectory_generator_config.min_vel_theta = parent_config.min_vel_theta;
    trajectory_generator_config.acc_lim_x = parent_config.acc_lim_x;
    trajectory_generator_config.acc_lim_y = parent_config.acc_lim_y;
    trajectory_generator_config.acc_lim_trans = parent_config.acc_lim_trans;
    trajectory_generator_config.acc_lim_theta = parent_config.acc_lim_theta;
}

template<class T, class U>
inline void populateDWAPlannerConfig(const T& parent_config, U& dwa_planner_config) {
    dwa_planner_config.trajectory_generation_frequency = parent_config.trajectory_generation_frequency;
    dwa_planner_config.continued_acceleration = parent_config.continued_acceleration;
    dwa_planner_config.vx_samples = parent_config.vx_samples;
    dwa_planner_config.vy_samples = parent_config.vy_samples;
    dwa_planner_config.vth_samples = parent_config.vth_samples;
    dwa_planner_config.sim_time = parent_config.sim_time;
    dwa_planner_config.sim_granularity = parent_config.sim_granularity;
    dwa_planner_config.angular_sim_granularity = parent_config.angular_sim_granularity;
    dwa_planner_config.path_distance_bias = parent_config.path_distance_bias;
    dwa_planner_config.goal_distance_bias = parent_config.goal_distance_bias;
    dwa_planner_config.goal_progress_distance_critic = parent_config.goal_progress_distance_critic;
    dwa_planner_config.goal_progress_k = parent_config.goal_progress_k;
    dwa_planner_config.obstacle_distance_bias = parent_config.obstacle_distance_bias;
    dwa_planner_config.obstacle_distance_k = parent_config.obstacle_distance_k;
    dwa_planner_config.obstacle_barrier_distance = parent_config.obstacle_barrier_distance;
    dwa_planner_config.twirling_bias = parent_config.twirling_bias;
    dwa_planner_config.stop_time_buffer = parent_config.stop_time_buffer;
    dwa_planner_config.oscillation_bias = parent_config.oscillation_bias;
    dwa_planner_config.oscillation_reset_dist = parent_config.oscillation_reset_dist;
    dwa_planner_config.oscillation_reset_angle = parent_config.oscillation_reset_angle;
    dwa_planner_config.alignment_bias = parent_config.alignment_bias;
    dwa_planner_config.goal_front_distance_bias = parent_config.goal_front_distance_bias;
    dwa_planner_config.forward_point_distance = parent_config.forward_point_distance;
    dwa_planner_config.scaling_speed = parent_config.scaling_speed;
    dwa_planner_config.max_scaling_factor = parent_config.max_scaling_factor;
    dwa_planner_config.sum_scores = parent_config.sum_scores;
    dwa_planner_config.cheat_factor = parent_config.cheat_factor;
    dwa_planner_config.prune_plan = parent_config.prune_plan;
    populateTrajectoryGeneratorConfig(parent_config, dwa_planner_config);
}

template<class T, class U>
void populatePanTiltConfig(const T& parent_config, U& pan_tilt_config) {
    pan_tilt_config.pan_default = parent_config.pan_default;
    pan_tilt_config.pan_max = parent_config.pan_max;
    pan_tilt_config.max_vel_pan = parent_config.max_vel_pan;
    pan_tilt_config.acc_lim_pan = parent_config.acc_lim_pan;

    pan_tilt_config.tilt_default = parent_config.tilt_default;
    pan_tilt_config.tilt_min = parent_config.tilt_min;
    pan_tilt_config.tilt_max = parent_config.tilt_max;
    pan_tilt_config.max_vel_tilt = parent_config.max_vel_tilt;
    pan_tilt_config.acc_lim_tilt = parent_config.acc_lim_tilt;

    pan_tilt_config.suppress_pan_tilt_motion = parent_config.suppress_pan_tilt_motion;

    pan_tilt_config.pan_tilt_alignment_bias = parent_config.pan_tilt_alignment_bias;
    pan_tilt_config.pan_tilt_alignment_k = parent_config.pan_tilt_alignment_k;
    pan_tilt_config.pan_alignment_critic = parent_config.pan_alignment_critic;
    pan_tilt_config.tilt_alignment_critic = parent_config.tilt_alignment_critic;

    pan_tilt_config.poi_bias = parent_config.poi_bias;
    pan_tilt_config.min_distance_to_tracked_pose = parent_config.min_distance_to_tracked_pose;
    
    pan_tilt_config.perception_path_tracking_bias = parent_config.perception_path_tracking_bias;
    pan_tilt_config.perception_path_tracking_look_ahead_distance =
            parent_config.perception_path_tracking_look_ahead_distance;
    
    pan_tilt_config.co_visibility_bias = parent_config.co_visibility_bias;
    pan_tilt_config.co_visibility_k = parent_config.co_visibility_k;
    pan_tilt_config.co_visibility_n_min = parent_config.co_visibility_n_min;
    pan_tilt_config.co_visibility_n_min_invalid = parent_config.co_visibility_n_min_invalid;
}

template<class T, class U>
void populateFullBodyTrajectoryGeneratorConfig(const T& parent_config, U& full_body_trajectory_generator_config) {
    full_body_trajectory_generator_config.pan_vel_samples = parent_config.pan_vel_samples;
    full_body_trajectory_generator_config.tilt_vel_samples = parent_config.tilt_vel_samples;
    full_body_trajectory_generator_config.repect_perception_cost_for_planning =
            parent_config.repect_perception_cost_for_planning;
    full_body_trajectory_generator_config.insert_zero_velocity_sample = parent_config.insert_zero_velocity_sample;
    populatePanTiltConfig(parent_config, full_body_trajectory_generator_config);
}

template<class T, class U>
void populatePATrajectoryPlannerConfig(const T& parent_config, U& pa_trajectory_planner_config) {
    populateDWAPlannerConfig(parent_config, pa_trajectory_planner_config);
    populateFullBodyTrajectoryGeneratorConfig(parent_config, pa_trajectory_planner_config);
    populatePanTiltConfig(parent_config, pa_trajectory_planner_config);
}
template<class T, class U>
void populateFeatureMap3DConfig(const T& parent_config, U& feature_map_3D_config) {
    feature_map_3D_config.max_distance_for_co_visibility = parent_config.max_distance_for_co_visibility;
    feature_map_3D_config.voxel_size = parent_config.voxel_size;
    feature_map_3D_config.feature_map_size = parent_config.feature_map_size;
    feature_map_3D_config.nth_pixel = parent_config.nth_pixel;
    feature_map_3D_config.feature_map_alpha = parent_config.feature_map_alpha;
    feature_map_3D_config.use_ray_tracing = parent_config.use_ray_tracing;
}

template<class T, class U>
void populateFeatureMap3DROSConfig(const T& parent_config, U& feature_map_3D_config_ROS) {
    feature_map_3D_config_ROS.max_feature_map_displacement = parent_config.max_feature_map_displacement;
    populateFeatureMap3DConfig(parent_config, feature_map_3D_config_ROS);
    populateTFLookupParams(parent_config, feature_map_3D_config_ROS);
}

template<class T, class U>
void populateFullBodyTrajectoryVisualizerConfig(const T& parent_config, U& full_body_trajectory_visualizer_config) {
    full_body_trajectory_visualizer_config.full_body_trajecotory_visualizer_line_width =
            parent_config.full_body_trajecotory_visualizer_line_width;
    full_body_trajectory_visualizer_config.full_body_trajecotory_visualizer_arrow_length =
            parent_config.full_body_trajecotory_visualizer_arrow_length;
    full_body_trajectory_visualizer_config.full_body_trajecotory_visualizer_shaft_diameter =
            parent_config.full_body_trajecotory_visualizer_shaft_diameter;
    full_body_trajectory_visualizer_config.full_body_trajecotory_visualizer_head_diameter =
            parent_config.full_body_trajecotory_visualizer_head_diameter;
    full_body_trajectory_visualizer_config.full_body_trajecotory_visualizer_head_length =
            parent_config.full_body_trajecotory_visualizer_head_length;
}

}  // end namespace trajectory_planner
}  // end namespace palp_trajectory_planning

#endif //PALP_TRAJECTORY_PLANNING_TRAJECTORYPLANNERPARAMETERSANDCONFIG_H
