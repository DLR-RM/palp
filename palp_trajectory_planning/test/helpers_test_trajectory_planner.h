//
// Created by fisc_m7 on 9/9/22.
//

#pragma once

// STD C
#include <math.h>

// STD C++
#include <vector>

// Boost
#include "boost/range/irange.hpp"

// yaml-cpp
#include "yaml-cpp/yaml.h"

// ROS
#include "angles/angles.h"
#include "rosbag/bag.h"
#include "rosbag/view.h"

// msgs
#include "nav_msgs/Path.h"
#include "sensor_msgs/CameraInfo.h"

// Grid Map
#include "grid_map_msgs/GridMap.h"
#include "grid_map_ros/GridMapRosConverter.hpp"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"

// palp_trajectory_planning
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

// test
#include "helpers_test_write_data.h"

using namespace palp_trajectory_planning::trajectory_planner;

namespace test_trajectory_planner {

inline std::string getLocalFrameName() { return "nav"; }
inline std::string getRobotFrameName() { return "base_link"; }
inline std::string getTCPBaseFrameName() { return "tcp_base"; }

inline std::vector<geometry_msgs::Point> getDefaultFootprint() {
    std::vector<geometry_msgs::Point> footprint;
    footprint.reserve(4);

    geometry_msgs::Point foot_1;
    foot_1.x = 10.1;
    foot_1.y = -6.8;
    foot_1.z = 0.0;
    footprint.push_back(foot_1);

    geometry_msgs::Point foot_2;
    foot_2.x = 10.1;
    foot_2.y = 6.8;
    foot_2.z = 0.0;
    footprint.push_back(foot_2);

    geometry_msgs::Point foot_3;
    foot_3.x = -10.1;
    foot_3.y = 6.8;
    foot_3.z = 0.0;
    footprint.push_back(foot_3);

    geometry_msgs::Point foot_4;
    foot_4.x = -10.1;
    foot_4.y = -6.8;
    foot_4.z = 0.0;
    footprint.push_back(foot_4);

    return footprint;
}

inline std::string getDefaultFootPrintAsString() {
    return "[[10.1, -6.8], [10.1, 6.8], [-10.1, 6.8], [-10.1, -6.8]]";
}

inline std::string getDefaultPanTiltFootPrintAsString() {
    return "[[1.5, -2.5], [1.5, 2.5], [-1.5, 2.5], [-1.5, -2.5]]";
}

inline std::vector<geometry_msgs::Point> getLRUFootprint() {
    std::vector<geometry_msgs::Point> footprint;
    footprint.reserve(4);

    geometry_msgs::Point foot_1;
    foot_1.x = 0.575;
    foot_1.y = -0.4;
    foot_1.z = 0.0;
    footprint.push_back(foot_1);

    geometry_msgs::Point foot_2;
    foot_2.x = 0.575;
    foot_2.y = 0.4;
    foot_2.z = 0.0;
    footprint.push_back(foot_2);

    geometry_msgs::Point foot_3;
    foot_3.x = -0.575;
    foot_3.y = 0.4;
    foot_3.z = 0.0;
    footprint.push_back(foot_3);

    geometry_msgs::Point foot_4;
    foot_4.x = -0.575;
    foot_4.y = -0.4;
    foot_4.z = 0.0;
    footprint.push_back(foot_4);

    return footprint;
}

inline std::string getLRUFootPrintAsString() {
    return "[[0.505, -0.375], [0.505, 0.375], [-0.505, 0.375], [-0.505, -0.375]]";
}

inline geometry_msgs::TransformStamped getLRUTransformRobotFrameToTCPBaseFrame() {
    geometry_msgs::PoseStamped pose_tcp_base_frame_in_robot_frame;
    pose_tcp_base_frame_in_robot_frame.pose.position.x = 0.16;
    pose_tcp_base_frame_in_robot_frame.pose.position.y = 0.0;
    pose_tcp_base_frame_in_robot_frame.pose.position.z = 0.5;
    tf::quaternionTFToMsg(tf::createIdentityQuaternion(), pose_tcp_base_frame_in_robot_frame.pose.orientation);
    pose_tcp_base_frame_in_robot_frame.header.frame_id = getRobotFrameName();

    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame =
            tf2_helpers::getTransformSourceFrameToTargetFrame(pose_tcp_base_frame_in_robot_frame,
                                                              getTCPBaseFrameName());

    return transform_robot_frame_to_tcp_base_frame;
}

inline geometry_msgs::TransformStamped getEtnaLRUTransformRobotFrameToTCPBaseFrame() {
    geometry_msgs::PoseStamped pose_tcp_base_frame_in_robot_frame;
    pose_tcp_base_frame_in_robot_frame.pose.position.x = 3.2;
    pose_tcp_base_frame_in_robot_frame.pose.position.y = 0.0;
    pose_tcp_base_frame_in_robot_frame.pose.position.z = 10;
    tf::quaternionTFToMsg(tf::createIdentityQuaternion(), pose_tcp_base_frame_in_robot_frame.pose.orientation);
    pose_tcp_base_frame_in_robot_frame.header.frame_id = getRobotFrameName();

    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame =
            tf2_helpers::getTransformSourceFrameToTargetFrame(pose_tcp_base_frame_in_robot_frame,
                                                              getTCPBaseFrameName());

    return transform_robot_frame_to_tcp_base_frame;
}

//! This uses the LRU footprint scaled to a resolution of 0.05
inline geometry_msgs::TransformStamped getDefaultTransformRobotFrameToTCPBaseFrame() {
    return getEtnaLRUTransformRobotFrameToTCPBaseFrame();
}

inline sensor_msgs::CameraInfo getDefaultCameraInfo() {
    sensor_msgs::CameraInfo camera_info;
    camera_info.width = 1292;
    camera_info.height = 964;
    camera_info.K = {1320.0, 0.0, 646,
                     0.0, 1320.0, 482,
                     0.0, 0.0, 1.0};

    return camera_info;
}

inline geometry_msgs::PoseStamped getPoseStampedAtOrigin() {
    geometry_msgs::PoseStamped pose_at_origin;
    pose_at_origin.pose = getZeroPose();
    //TODO populate header

    return pose_at_origin;
}

inline std::vector<nav_msgs::Path> get8DirectionsPaths() {
    // we create 8 paths in total, all as straight lines and evenly spaced by theta
    // starting with pure x orientation and rotating counterclockwise
    const size_t parts_of_circle = 8;

    std::vector<nav_msgs::Path> paths;
    paths.reserve(parts_of_circle);
    for (auto part : boost::irange(0, static_cast<int>(parts_of_circle))) {
        // all paths are filled with 30 points, separated by 1.0m
        const size_t num_points = 30;

        nav_msgs::Path path;
        path.poses.reserve(num_points);
        for (auto i : boost::irange(0, static_cast<int>(num_points))) {
            const double yaw = part * 2 * M_PI / parts_of_circle;
            const double position_x = cos(yaw) * i;
            const double position_y = sin(yaw) * i;

            geometry_msgs::PoseStamped pose;
            pose.pose = getGroundBasedRobotPose(static_cast<float>(position_x),
                                                static_cast<float>(position_y),
                                                static_cast<float>(yaw));
            path.poses.push_back(pose);
        }
        paths.push_back(path);
    }

    return paths;
}

inline nav_msgs::Path getStraightLinePath(const geometry_msgs::Point& start, const geometry_msgs::Point& goal) {
    const Eigen::Vector2f delta = {goal.x - start.x, goal.y - start.y};
    const int steps = std::floor(delta.norm());
    const float step_length = delta.norm() / static_cast<float>(steps);
    const Eigen::Vector2f direction = 1.0 / delta.norm() * delta;

    nav_msgs::Path path;
    path.poses.reserve(steps + 1);
    Eigen::Vector2f point_along_path {start.x, start.y};
    for (auto i : boost::irange(0, static_cast<int>(steps + 1))) {
        point_along_path += step_length * direction;

        geometry_msgs::PoseStamped pose;
        pose.pose = getGroundBasedRobotPose(static_cast<float>(point_along_path.x()),
                                            static_cast<float>(point_along_path.y()),
                                            static_cast<float>(0.0));
        path.poses.push_back(pose);
    }

    return path;
}

inline std::vector<Trajectory> get8DirectionsTrajectories() {
    // we create 8 trajectories in total, all as straight lines and evenly spaced by theta
    const size_t parts_of_circle = 8;

    std::vector<Trajectory> trajectories;
    trajectories.reserve(parts_of_circle);
    for (auto part : boost::irange(0, static_cast<int>(parts_of_circle))) {
        // all trajectories are filled with 20 points, separated by 1.0s and linear velocity of 1.0m/s
        const size_t num_points = 20;
        const double time_delta = 1.0;
        const double position_x_initial = 0.0;
        const double position_y_initial = 0.0;
        const double angle_yaw_initial = part * 2 * M_PI / parts_of_circle;
        const double velocity_linear = 1.0;
        const double velocity_linear_x = cos(part * 2 * M_PI / parts_of_circle) * velocity_linear;
        const double velocity_linear_y = sin(part * 2 * M_PI / parts_of_circle) * velocity_linear;
        const double velocity_rotational_theta = 0.0;

        Trajectory trajectory(velocity_linear_x, velocity_linear_y, velocity_rotational_theta, time_delta, num_points);
        trajectory.cost_ = 0.0;
        for (auto i : boost::irange(0, static_cast<int>(num_points))) {
            const double time = i * time_delta;
            const double position_x = position_x_initial +
                    cos(part * 2 * M_PI / parts_of_circle) * velocity_linear * time;
            const double position_y = position_y_initial +
                    sin(part * 2 * M_PI / parts_of_circle) * velocity_linear * time;
            const double orientation_theta = angle_yaw_initial + velocity_rotational_theta * time;

            trajectory.setPoint(i, position_x, position_y, orientation_theta);
        }
        trajectories.push_back(trajectory);
    }

    return trajectories;
}

inline std::vector<FullBodyTrajectory> get5ViewingDirectionsFullBodyTrajectories() {
    // we create 5 trajectories in total, all as straight line and with 5 evenly spaced pan velocities
    const auto straight_line_body_trajectory = get8DirectionsTrajectories()[0];
    // all trajectories are filled with 20 points, separated by 1.0s and linear velocity of 1.0m/s
    const size_t num_points = straight_line_body_trajectory.getPointsSize();
    const double time_delta = straight_line_body_trajectory.time_delta_;
    const double total_time = static_cast<double>(num_points) * time_delta;
    // the angles are +-45 and +-90 in rad
    const std::vector<double> velocities_rotational_pan =
            {-1.5708 / total_time, -0.785398 / total_time, 0.0, 0.785398 / total_time, 1.5708 / total_time};

    std::vector<FullBodyTrajectory> full_body_trajectories;
    full_body_trajectories.reserve(velocities_rotational_pan.size());
    for (auto velocity_rotational_pan : velocities_rotational_pan) {

        FullBodyTrajectory full_body_trajectory(straight_line_body_trajectory);
        for (auto i : boost::irange(0, static_cast<int>(num_points))) {
            trajectory_msgs::JointTrajectoryPoint full_body_trajectory_point;
            full_body_trajectory.getPoint(i, full_body_trajectory_point);

            const double time = i * time_delta;
            const double orientation_pan = velocity_rotational_pan * time;

            full_body_trajectory_point.positions[3] = orientation_pan;
            full_body_trajectory_point.velocities[3] = velocity_rotational_pan;

            full_body_trajectory_point.positions[4] = 0.33;
            full_body_trajectory.setPoint(i, full_body_trajectory_point);
        }

        full_body_trajectories.push_back(full_body_trajectory);
    }

    return full_body_trajectories;
}

inline geometry_msgs::PoseStamped getPOIForCostFunctionTest() {
    geometry_msgs::PoseStamped poi;
    poi.pose.position.x = 35.0;
    poi.pose.position.y = -10.0;
    poi.pose.position.z = 0.0;
    tf::quaternionTFToMsg(tf::createIdentityQuaternion(), poi.pose.orientation);
    poi.header.frame_id = getLocalFrameName();

    return poi;
}

inline grid_map::GridMap loadGridmap(const std::string& filename_grid_map) {
    rosbag::Bag bag{filename_grid_map, rosbag::bagmode::Read};

    rosbag::View view(bag, rosbag::TopicQuery("cost_map"));
    // we only have a single message in the bagfile. We test for this assumption and access it directly with begin().
    if (view.size() != 1) {
        throw;
    }

    auto grid_map_as_message = view.begin()->instantiate<grid_map_msgs::GridMap>();
    if (grid_map_as_message == nullptr) {
        throw;
    }

    grid_map::GridMap grid_map;
    if (!grid_map::GridMapRosConverter::fromMessage(*grid_map_as_message, grid_map)) {
        throw;
    }

    return grid_map;
}

inline grid_map::Position pfmIndexedToGridmapPosition(const grid_map::GridMap& gridmap,
                                                      const grid_map::Index& pfm_index) {
        grid_map::Index gridmap_index{-1 * pfm_index.x(), -1 * pfm_index.y()};
        grid_map::Position gridmap_position;
        gridmap.getPosition(gridmap_index, gridmap_position);

        return gridmap_position;
}

inline geometry_msgs::PoseStamped pfmIndexedToGridmapPosition(const grid_map::GridMap& gridmap,
                                                              const geometry_msgs::PoseStamped& pfm_index) {
    grid_map::Position gridmap_position =
            pfmIndexedToGridmapPosition(gridmap, {pfm_index.pose.position.x, pfm_index.pose.position.y});

    geometry_msgs::PoseStamped gridmap_pose_stamped{pfm_index};
    gridmap_pose_stamped.pose.position.x = gridmap_position.x();
    gridmap_pose_stamped.pose.position.y = gridmap_position.y();

    return gridmap_pose_stamped;
}

inline grid_map::Position gridmapPositionToGridmapIndexed(const grid_map::GridMap& gridmap,
                                                          const grid_map::Position& gridmap_position) {
    grid_map::Index index;
    gridmap.getIndex(gridmap_position, index);

    return {index.x(), index.y()};
}

inline grid_map::Position gridmapPositionToGridmapUntruncatedIndexed(const grid_map::GridMap& gridmap,
                                                                     const grid_map::Position& gridmap_position) {
    grid_map::Position index_untruncated{
        -1 * (gridmap_position.x() - gridmap.getLength()[0] / 2) / gridmap.getResolution(),
        -1 * (gridmap_position.y() - gridmap.getLength()[1] / 2) / gridmap.getResolution()};

    return index_untruncated;
}

inline grid_map::Position gridmapPositionToPfmIndexed(const grid_map::GridMap& gridmap,
                                                      const grid_map::Position& gridmap_position) {
    grid_map::Position gridmap_indexed = gridmapPositionToGridmapIndexed(gridmap, gridmap_position);
    grid_map::Position pfm_indexed{-1 * gridmap_indexed.x(), -1 * gridmap_indexed.y()};

    return pfm_indexed;
}

inline geometry_msgs::PoseStamped gridmapPositionToPfmIndexed(const grid_map::GridMap& gridmap,
                                                              const geometry_msgs::PoseStamped& gridmap_position) {
    grid_map::Position pfm_position = gridmapPositionToPfmIndexed(gridmap,
                grid_map::Position{gridmap_position.pose.position.x, gridmap_position.pose.position.y});

    geometry_msgs::PoseStamped pfm_pose_stamped{gridmap_position};
    pfm_pose_stamped.pose.position.x = pfm_position.x();
    pfm_pose_stamped.pose.position.y = pfm_position.y();

    return pfm_pose_stamped;
}

inline FullBodyTrajectory gridmapPositionToPfmIndexed(const grid_map::GridMap& gridmap,
                                                      const FullBodyTrajectory& full_body_trajectory) {
    FullBodyTrajectory full_body_trajectory_pfm_indexed{full_body_trajectory};
    for (size_t i = 0; i < full_body_trajectory_pfm_indexed.getSize(); i++){
        // the full body trajectory is in position of the full map. For visualization we export it in index
        // but don't truncate to integer values
        trajectory_msgs::JointTrajectoryPoint joint_trajectory_point;
        full_body_trajectory_pfm_indexed.getPoint(i, joint_trajectory_point);

        grid_map::Position pfm_indexed =
                gridmapPositionToPfmIndexed(gridmap,grid_map::Position{joint_trajectory_point.positions[0],
                                                    joint_trajectory_point.positions[1]});

        joint_trajectory_point.positions[0] = pfm_indexed.x();
        joint_trajectory_point.positions[1] = pfm_indexed.y();
        full_body_trajectory_pfm_indexed.setPoint(i, joint_trajectory_point);
    }

    return full_body_trajectory_pfm_indexed;
}

inline void getEtnaMapAndPlanInEtnaGridmap(grid_map::GridMap& etna_map,
                                           std::vector<geometry_msgs::PoseStamped>& etna_plan) {
    loadGridmapFromPfm("test/data/etna_aggregated_cost_map.pfm", 0.05, grid_map::Position{0.0, 0.0}, etna_map);

    etna_plan = readPathFromBag("test/data/etna_plan.bag").poses;
    for (auto& pose_stamped : etna_plan) {
        pose_stamped = pfmIndexedToGridmapPosition(etna_map, pose_stamped);
        pose_stamped.pose.position.z = 0.0;
    }
}

template<class T>
void populateDWAPlannerConfig(const std::string& filename, T& config) {
    YAML::Node config_as_yaml = YAML::LoadFile(filename);

    config.trajectory_generation_frequency = config_as_yaml["trajectory_generation_frequency"].as<
            typeof(T::trajectory_generation_frequency)>();
    config.continued_acceleration = config_as_yaml["continued_acceleration"].as<
            typeof(T::continued_acceleration)>();
    config.vx_samples = config_as_yaml["vx_samples"].as<
            typeof(T::vx_samples)>();
    config.vy_samples = config_as_yaml["vy_samples"].as<
            typeof(T::vy_samples)>();
    config.vth_samples = config_as_yaml["vth_samples"].as<
            typeof(T::vth_samples)>();
    config.sim_time = config_as_yaml["sim_time"].as<
            typeof(T::sim_time)>();
    config.sim_granularity = config_as_yaml["sim_granularity"].as<
            typeof(T::sim_granularity)>();
    config.angular_sim_granularity = config_as_yaml["angular_sim_granularity"].as<
            typeof(T::angular_sim_granularity)>();
    config.path_distance_bias = config_as_yaml["path_distance_bias"].as<
            typeof(T::path_distance_bias)>();
    config.goal_distance_bias = config_as_yaml["goal_distance_bias"].as<
            typeof(T::goal_distance_bias)>();
    config.goal_progress_distance_critic = config_as_yaml["goal_progress_distance_critic"].as<
            typeof(T::goal_progress_distance_critic)>();
    config.goal_progress_k = config_as_yaml["goal_progress_k"].as<
            typeof(T::goal_progress_k)>();
    config.obstacle_distance_bias = config_as_yaml["obstacle_distance_bias"].as<
            typeof(T::obstacle_distance_bias)>();
    config.obstacle_distance_k = config_as_yaml["obstacle_distance_k"].as<
            typeof(T::obstacle_distance_k)>();
    config.obstacle_barrier_distance = config_as_yaml["obstacle_barrier_distance"].as<
            typeof(T::obstacle_barrier_distance)>();
    config.twirling_bias = config_as_yaml["twirling_bias"].as<
            typeof(T::twirling_bias)>();
    config.stop_time_buffer = config_as_yaml["stop_time_buffer"].as<
            typeof(T::stop_time_buffer)>();
    config.oscillation_bias = config_as_yaml["oscillation_bias"].as<
            typeof(T::oscillation_bias)>();
    config.oscillation_reset_dist = config_as_yaml["oscillation_reset_dist"].as<
            typeof(T::oscillation_reset_dist)>();
    config.oscillation_reset_angle = config_as_yaml["oscillation_reset_angle"].as<
            typeof(T::oscillation_reset_angle)>();
    config.goal_front_distance_bias = config_as_yaml["goal_front_distance_bias"].as<
            typeof(T::goal_front_distance_bias)>();
    config.alignment_bias = config_as_yaml["alignment_bias"].as<
            typeof(T::alignment_bias)>();
    config.forward_point_distance = config_as_yaml["forward_point_distance"].as<
            typeof(T::forward_point_distance)>();
    config.scaling_speed = config_as_yaml["scaling_speed"].as<
            typeof(T::scaling_speed)>();
    config.max_scaling_factor = config_as_yaml["max_scaling_factor"].as<
            typeof(T::max_scaling_factor)>();
    config.sum_scores = config_as_yaml["sum_scores"].as<
            typeof(T::sum_scores)>();
    config.cheat_factor = config_as_yaml["cheat_factor"].as<
            typeof(T::cheat_factor)>();
    config.max_vel_trans = config_as_yaml["max_vel_trans"].as<
            typeof(T::max_vel_trans)>();
    config.min_vel_trans = config_as_yaml["min_vel_trans"].as<
            typeof(T::min_vel_trans)>();
    config.max_vel_x = config_as_yaml["max_vel_x"].as<
            typeof(T::max_vel_x)>();
    config.min_vel_x = config_as_yaml["min_vel_x"].as<
            typeof(T::min_vel_x)>();
    config.max_vel_y = config_as_yaml["max_vel_y"].as<
            typeof(T::max_vel_y)>();
    config.min_vel_y = config_as_yaml["min_vel_y"].as<
            typeof(T::min_vel_y)>();
    config.max_vel_theta = config_as_yaml["max_vel_theta"].as<
            typeof(T::max_vel_theta)>();
    config.min_vel_theta = config_as_yaml["min_vel_theta"].as<
            typeof(T::min_vel_theta)>();
    config.acc_lim_x = config_as_yaml["acc_lim_x"].as<
            typeof(T::acc_lim_x)>();
    config.acc_lim_y = config_as_yaml["acc_lim_y"].as<
            typeof(T::acc_lim_y)>();
    config.acc_lim_theta = config_as_yaml["acc_lim_theta"].as<
            typeof(T::acc_lim_theta)>();
    config.acc_lim_trans = config_as_yaml["acc_lim_trans"].as<
            typeof(T::acc_lim_trans)>();
}

template<class T>
void populateDWAPlannerTestConfig(T& config) {
    populateDWAPlannerConfig("test/data/dwa_planner_test_config.yaml", config);
}

template<class T>
void populateLRUDWAPlannerTestConfig(T& config) {
    populateDWAPlannerConfig("test/data/LRU_dwa_planner_test_config.yaml", config);
}

template<class T>
void populatePanTiltConfig(const::std::string& filename, T& config) {
    YAML::Node config_as_yaml = YAML::LoadFile(filename);

    config.pan_default = config_as_yaml["pan_default"].as<
            typeof(T::pan_default)>();
    config.pan_max = config_as_yaml["pan_max"].as<
            typeof(T::pan_max)>();
    config.tilt_default = config_as_yaml["tilt_default"].as<
            typeof(T::tilt_default)>();
    config.tilt_min = config_as_yaml["tilt_min"].as<
            typeof(T::tilt_min)>();
    config.tilt_max = config_as_yaml["tilt_max"].as<
            typeof(T::tilt_max)>();
    config.suppress_pan_tilt_motion = config_as_yaml["suppress_pan_tilt_motion"].as<
            typeof(T::suppress_pan_tilt_motion)>();
    config.pan_tilt_alignment_bias = config_as_yaml["pan_tilt_alignment_bias"].as<
            typeof(T::pan_tilt_alignment_bias)>();
    config.pan_tilt_alignment_k = config_as_yaml["pan_tilt_alignment_k"].as<
            typeof(T::pan_tilt_alignment_k)>();
    config.pan_alignment_critic = config_as_yaml["pan_alignment_critic"].as<
            typeof(T::pan_alignment_critic)>();
    config.tilt_alignment_critic = config_as_yaml["tilt_alignment_critic"].as<
            typeof(T::tilt_alignment_critic)>();
    config.poi_bias = config_as_yaml["poi_bias"].as<
            typeof(T::poi_bias)>();
    config.min_distance_to_tracked_pose = config_as_yaml["min_distance_to_tracked_pose"].as<
            typeof(T::min_distance_to_tracked_pose)>();
    config.perception_path_tracking_bias = config_as_yaml["perception_path_tracking_bias"].as<
            typeof(T::perception_path_tracking_bias)>();
    config.perception_path_tracking_look_ahead_distance =
            config_as_yaml["perception_path_tracking_look_ahead_distance"].as<
            typeof(T::perception_path_tracking_look_ahead_distance)>();
    config.co_visibility_bias = config_as_yaml["co_visibility_bias"].as<
            typeof(T::co_visibility_bias)>();
    config.co_visibility_k = config_as_yaml["co_visibility_k"].as<
            typeof(T::co_visibility_k)>();
    config.co_visibility_n_min = config_as_yaml["co_visibility_n_min"].as<
            typeof(T::co_visibility_n_min)>();
    config.co_visibility_n_min_invalid = config_as_yaml["co_visibility_n_min_invalid"].as<
            typeof(T::co_visibility_n_min_invalid)>();
}

template<class T>
void populateFeatureMap3DConfig(const::std::string& filename, T& config) {
    YAML::Node config_as_yaml = YAML::LoadFile(filename);

    config.max_distance_for_co_visibility = config_as_yaml["max_distance_for_co_visibility"].as<
            typeof(T::max_distance_for_co_visibility)>();
    config.voxel_size = config_as_yaml["voxel_size"].as<
            typeof(T::voxel_size)>();
    config.feature_map_size = config_as_yaml["feature_map_size"].as<
            typeof(T::feature_map_size)>();
    config.nth_pixel = config_as_yaml["nth_pixel"].as<
            typeof(T::nth_pixel)>();
    config.feature_map_alpha = config_as_yaml["feature_map_alpha"].as<
            typeof(T::feature_map_alpha)>();
    config.use_ray_tracing = config_as_yaml["use_ray_tracing"].as<
            typeof(T::use_ray_tracing)>();
}

template<class T>
void populatePOITestConfig(T& config) {
    populatePanTiltConfig("test/data/poi_test_config.yaml", config);
}

template<class T>
void populatePerceptionPathTrackingTestConfig(T& config) {
    populatePanTiltConfig("test/data/perception_path_tracking_test_config.yaml", config);
}

template<class T>
void populateCoVisibilityPanTiltTestConfig(T& config) {
    populatePanTiltConfig("test/data/co_visibility_test_config.yaml", config);
}

template<class T>
void populateFeatureMap3DTestConfig(T& config) {
    populateFeatureMap3DConfig("test/data/co_visibility_test_config.yaml", config);
}

template<class T>
void populateLShapedPanTiltTestConfig(T& config) {
    populatePanTiltConfig("test/data/L_shaped_test_config.yaml", config);
}

template<class T>
void populateLShapedFeatureMap3DTestConfig(T& config) {
    populateFeatureMap3DConfig("test/data/L_shaped_test_config.yaml", config);
}

template<class T>
void populateFullBodyTrajectoryGeneratorConfig(const std::string& filename, T& config) {
    YAML::Node config_as_yaml = YAML::LoadFile(filename);

    config.pan_max = config_as_yaml["pan_max"].as<
            typeof(T::pan_max)>();
    config.max_vel_pan = config_as_yaml["max_vel_pan"].as<
            typeof(T::max_vel_pan)>();
    config.acc_lim_pan = config_as_yaml["acc_lim_pan"].as<
            typeof(T::acc_lim_pan)>();
    config.tilt_max = config_as_yaml["tilt_max"].as<
            typeof(T::tilt_max)>();
    config.tilt_min = config_as_yaml["tilt_min"].as<
            typeof(T::tilt_min)>();
    config.max_vel_tilt = config_as_yaml["max_vel_tilt"].as<
            typeof(T::max_vel_tilt)>();
    config.acc_lim_tilt = config_as_yaml["acc_lim_tilt"].as<
            typeof(T::acc_lim_tilt)>();
    config.pan_vel_samples = config_as_yaml["pan_vel_samples"].as<
            typeof(T::pan_vel_samples)>();
    config.tilt_vel_samples = config_as_yaml["tilt_vel_samples"].as<
            typeof(T::tilt_vel_samples)>();
    config.repect_perception_cost_for_planning = config_as_yaml["repect_perception_cost_for_planning"].as<
            typeof(T::repect_perception_cost_for_planning)>();
    config.insert_zero_velocity_sample = config_as_yaml["insert_zero_velocity_sample"].as<
            typeof(T::insert_zero_velocity_sample)>();
}

template<class T>
void populateFullBodyTrajectoryGeneratorTestConfig(T& config) {
    populateFullBodyTrajectoryGeneratorConfig("test/data/full_body_trajectory_generator_test_config.yaml", config);
}

template<class T>
void populateFullBodyTrajectoryGeneratorConfigForPAPlannerTest(T& config) {
    populateFullBodyTrajectoryGeneratorConfig(
            "test/data/full_body_trajectory_generator_config_for_pa_planner_test.yaml", config);
}

template<class T>
void populateLRUFullBodyTrajectoryGeneratorConfig(T& config) {
    populateFullBodyTrajectoryGeneratorConfig(
            "test/data/LRU_full_body_trajectory_generator_config.yaml", config);
}

}   // namespace test_trajectory_planner
