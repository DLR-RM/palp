//
// Created by fisc_m7 on 5/1/24.
//

#pragma once

// std
#include <memory>

// boost
#include <boost/thread.hpp>

// ros
#include <angles/angles.h>
#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <trajectory_msgs/JointTrajectory.h>

// tf2
#include "tf2_ros/buffer.h"

// RMC
#include "rmc_control_msgs/PantiltCmd.h"
#include "rmc_control_msgs/JointTrajectories.h"

// costmap2d
#include <palp_trajectory_planning/costmap_2d/ros/Costmap2DROS.h>

// trajectory planner
#include <palp_trajectory_planning/trajectory_planner/ros/BaseLocalPlannerROS.h>
#include <palp_trajectory_planning/trajectory_planner/FeatureMap3D.h>
#include <palp_trajectory_planning/trajectory_planner/ros/FeatureMap3DROS.h>
#include <palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h>
#include <palp_trajectory_planning/trajectory_planner/ros/FullBodyTrajectoryVisualizer.h>
#include <palp_trajectory_planning/trajectory_planner/ros/LatchedStopRotateControllerROS.h>
#include <palp_trajectory_planning/trajectory_planner/DWAPlanner.h>
#include <palp_trajectory_planning/trajectory_planner/ros/OdometryHelperROS.h>
#include <palp_trajectory_planning/trajectory_planner/ros/PanTiltOdometryHelperROS.h>
#include <palp_trajectory_planning/trajectory_planner/PATrajectoryPlanner.h>
#include <palp_trajectory_planning/trajectory_planner/PATrajectoryPlannerUtil.h>
#include <palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h>
#include <palp_trajectory_planning/trajectory_planner/ros/utilROS.h>
#include <palp_trajectory_planning/trajectory_planner/VelocityCommandLowPassFilter.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
* @class PATrajectoryPlannerROS
* @brief ROS Wrapper for the DWAPlanner that adheres to the
* BaseLocalPlannerROS interface and can be used as a plugin for move_base.
*/
class PATrajectoryPlannerROS {
public:
  /**
   * @brief  Constructor for PATrajectoryPlannerROS wrapper
   */
  PATrajectoryPlannerROS(ros::NodeHandle node_handle,
                         std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                         std::shared_ptr<costmap_2d::Costmap2DROS> costmap_2d_ros,
                         std::shared_ptr<FeatureMap3DROS> feature_map_3d_ros) :
                         costmap_ros_(costmap_2d_ros),
                         feature_map_3d_ros_(feature_map_3d_ros),
                         parameters_(std::make_shared<PATrajectoryPlannerROSParameters>(ros::NodeHandle{"~"})),
                         odometry_helper_ros_(std::make_shared<OdometryHelperROS>(node_handle, tf_buffer)),
                         pan_tilt_odometry_helper_ros_(node_handle, tf_buffer),
                         POI_path_tracking_publisher_(node_handle.advertise<geometry_msgs::PointStamped>(
                                 "POI_path_tracking", 1)),
                         best_full_body_trajectory_publisher_(node_handle.advertise<trajectory_msgs::JointTrajectory>(
                                 "full_body_trajectory", 1)),
                         all_explored_publisher_(node_handle.advertise<rmc_control_msgs::JointTrajectories>(
                                 "all_explored_full_body_trajectory", 1)),
                         best_full_body_trajectory_marker_publisher_(
                             node_handle.advertise<visualization_msgs::MarkerArray>("full_body_trajectory_marker", 1)),
                         all_explored_marker_publisher_(
                                 node_handle.advertise<visualization_msgs::MarkerArray>(
                                         "all_explored_full_body_trajectory_marker", 1)) {
      parameters_->fromParamServer();

      const auto transform_robot_frame_to_tcp_base_frame =
              getTransformRobotFrameToTCPBaseFrame(tf_buffer,
                                                   parameters_->tcp_base_frame,
                                                   parameters_->robot_frame,
                                                   ros::Duration(parameters_->waitForTransform_timeout));

      pa_trajectory_planner_util_ =
              std::make_shared<PATrajectoryPlannerUtil>(feature_map_3d_ros->getFeatureMap(),
                                                        getCameraInfo(node_handle),
                                                        transform_robot_frame_to_tcp_base_frame);

      full_body_trajectory_visualizer_ =
              std::make_unique<FullBodyTrajectoryVisualizer>(transform_robot_frame_to_tcp_base_frame);

      auto local_planner_util = std::make_shared<LocalPlannerUtil>();
      local_planner_util->setCostMap(costmap_ros_->getCostmap());
      local_planner_util_ros_ = std::make_shared<LocalPlannerUtilROS>();
      local_planner_util_ros_->initialize(node_handle, tf_buffer, local_planner_util);

      pa_trajectory_planner_ = std::make_shared<PATrajectoryPlanner>(pa_trajectory_planner_util_, local_planner_util);

      map_viz_.initialize(node_handle,
                          local_planner_util_ros_,
                          boost::bind(
                                  &PATrajectoryPlanner::getCellCosts, pa_trajectory_planner_, _1, _2, _3, _4, _5, _6));
      reconfig_server_ =
              std::make_shared<dynamic_reconfigure::Server<PATrajectoryPlannerROSConfig>>(ros::NodeHandle{"~"});
      dynamic_reconfigure::Server<PATrajectoryPlannerROSConfig>::CallbackType cb =
              boost::bind(&PATrajectoryPlannerROS::reconfigureRequest, this, _1, _2);
      reconfig_server_->setCallback(cb);
  };

  /**
   * @brief  Destructor for the wrapper
   */
  ~PATrajectoryPlannerROS()=default;

  //! updates the cost map, call before computing velocity commands
  void setCostMap(const costmap_2d::Costmap2D& costmap) {
      local_planner_util_ros_->setCostMap(costmap);
  }

  ros::Time getLastCostMapUpdate() {
      return local_planner_util_ros_->getCostmap()->getStamp();
  }

  ros::Time getLastPathUpdate() {
      return last_path_update_;
  }

  /**
   * @brief  Given the current position, orientation, and velocity of the robot,
   * compute velocity commands to send to the base
   * @param cmd_vel Will be filled with the velocity command to be passed to the robot base
   * @return True if a valid trajectory was found, false otherwise
   */
  bool computeVelocityCommands(geometry_msgs::Twist& body_velocities,
                               rmc_control_msgs::PantiltCmd& pan_tilt_velocities) {
      boost::mutex::scoped_lock lock(parameter_mutex_);

      geometry_msgs::PoseStamped current_pose;
      if (!local_planner_util_ros_->getRobotPoseInGlobalFrame(current_pose)) {
          ROS_ERROR("Could not get robot pose");
          return false;
      }

      geometry_msgs::PoseStamped current_velocity;
      odometry_helper_ros_->odometry_helper.getRobotVel(current_velocity);
      if (parameters_->assume_car_like_motion) {
          current_velocity.pose.position.y = 0;
      }

      //TODO create a constant pan_tilt_positions vector here by querying of we only have a single pan/tilt sample
      // this part should be moved to the pan tilt generation step
      // if we command pan tlt velocities, they need to be deisgned to track the default -> rather overrule
      // vel command and rather give position command to pan tilt in this case!
      Eigen::Vector2f current_pan_tilt_position = pan_tilt_odometry_helper_ros_.getPanTiltAngles();
      if (1.0 == parameters_->pan_vel_samples) {
          current_pan_tilt_position[0] = static_cast<float>(parameters_->pan_default);
      }
      if (1.0 == parameters_->tilt_vel_samples) {
          current_pan_tilt_position[1] = static_cast<float>(parameters_->tilt_default);
      }

      const Eigen::Vector2f current_pan_tilt_velocity= pan_tilt_odometry_helper_ros_.getPanTiltAngularVelocities();

      std::vector<geometry_msgs::PoseStamped> transformed_plan;
      if (!local_planner_util_ros_->getLocalPlan(current_pose, transformed_plan)) {
          ROS_ERROR("Could not get local plan");
          return false;
      }

      pa_trajectory_planner_->updatePlanAndLocalCosts(current_pose, transformed_plan, costmap_ros_->getRobotFootprint());
      publishPOIPathTracking();

      if (parameters_->co_visibility_bias > 0.0) {
          feature_map_3d_ros_->prepareFeatures(
                  full_body_trajectory::getStaticJointTrajectoryPoint(current_pose.pose, current_pan_tilt_position));
      }

      Eigen::Vector3f command_body_velocities;
      Eigen::Vector2f command_pan_tilt_velocities;
      FullBodyTrajectory best_full_body_trajectory;
      std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored =
              std::make_shared<std::vector<FullBodyTrajectory>>();
      const bool success =  pa_trajectory_planner_->findBestFullBodyTrajectory(current_pose,
                                                                               current_velocity,
                                                                               current_pan_tilt_position,
                                                                               current_pan_tilt_velocity,
                                                                               command_body_velocities,
                                                                               command_pan_tilt_velocities,
                                                                               best_full_body_trajectory,
                                                                               all_explored);
      map_viz_.publishCostCloud();

      // we pass the same header to each stamped message to associate messages of the same planning step
      std_msgs::Header header;
      header.frame_id = parameters_->global_frame;
      header.stamp = ros::Time::now();
      if (success) {
          velocity_command_low_pass_filter.filter(command_body_velocities,
                                                  command_pan_tilt_velocities,
                                                  body_velocities,
                                                  pan_tilt_velocities);
          pan_tilt_velocities = invertPanTiltCommand(pan_tilt_velocities);

          publishBestFullBodyTrajectory(best_full_body_trajectory, header);
          publishAllExplored(all_explored, header);
          publishBestFullBodyTrajectoryMarker(best_full_body_trajectory, header);
          publishAllExploredMarkers(all_explored, header);

          return true;
      } else {
          publishDeletedBestFullBodyTrajectoryMarker();
          publishAllExploredMarkers(all_explored, header);
          ROS_WARN_STREAM("Perception-aware trajectory planner failed to find a trajectory.");
          return false;
      }
  };

  /**
   * @brief Set the plan for a new goal that the local planner is following. This will reset all internal states.
   * @param orig_global_plan The plan to pass to the controller
   * @return True if the plan was updated successfully, false otherwise
   */
  bool setPlanForNewGoal(const nav_msgs::Path& orig_global_plan) {
      velocity_command_low_pass_filter.resetFilter();

      ROS_INFO("Got plan to new goal");
      if (pa_trajectory_planner_->setPlanForNewGoal(orig_global_plan.poses)) {
          last_path_update_ = orig_global_plan.header.stamp;
          return true;
      } else {
          return false;
      }
  }

  /**
   * @brief Update the plan for the current goal that the local planner is following. This will only conditionally
   * reset internal states.
   * @param orig_global_plan The updated  plan to pass to the local planner
   * @return True if the plan was updated successfully, false otherwise
   */
  bool updatePlanForCurrentGoal(const nav_msgs::Path& plan) {
      if (pa_trajectory_planner_->setPlanForNewGoal(plan.poses)) {
          last_path_update_ = plan.header.stamp;
          return true;
      } else {
          return false;
      }
  }

  /**
   * @brief  Check if the goal pose has been achieved
   * @param current_distance_to_goal current distance to goal, set to -1 if distance could not be obtained.
   * @return True if achieved, false otherwise
   */
  bool isGoalReached(double& current_distance_to_goal) {
      return local_planner_util_ros_->isGoalReached(current_distance_to_goal);
  }

  /**
   * @brief publishes empty marker arrays to overwrite rviz visualization
   */
  void publishDeletedMarkers() {
      publishDeletedBestFullBodyTrajectoryMarker();
      publishDeletedAllExploredMarkers();
  }

private:
  // don't change the order of private members as it will break the initialization
  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<FeatureMap3DROS> feature_map_3d_ros_;
  std::shared_ptr<PATrajectoryPlannerROSParameters> parameters_;

  std::shared_ptr<OdometryHelperROS> odometry_helper_ros_;
  std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros_;
  PanTiltOdometryHelperROS pan_tilt_odometry_helper_ros_;

  std::shared_ptr<PATrajectoryPlannerUtil> pa_trajectory_planner_util_;

  std::shared_ptr<PATrajectoryPlanner> pa_trajectory_planner_;

  FullBodyVelocityCommandLowPassFilter velocity_command_low_pass_filter;
  rmc_control_msgs::PantiltCmd invertPanTiltCommand(const rmc_control_msgs::PantiltCmd& pan_tilt_cmd) {
      rmc_control_msgs::PantiltCmd inverted_pan_tilt_cmd;
      inverted_pan_tilt_cmd.pan = parameters_->invert_pan_command ? -1 * pan_tilt_cmd.pan : pan_tilt_cmd.pan;
      inverted_pan_tilt_cmd.tilt = parameters_->invert_tilt_command ? -1 * pan_tilt_cmd.tilt : pan_tilt_cmd.tilt;
      inverted_pan_tilt_cmd.cmd_angle = pan_tilt_cmd.cmd_angle;
      inverted_pan_tilt_cmd.set_null = pan_tilt_cmd.set_null;

      return inverted_pan_tilt_cmd;
  }

  ros::Time last_path_update_;

  ros::Publisher best_full_body_trajectory_publisher_;
  void publishBestFullBodyTrajectory(const FullBodyTrajectory& best_full_body_trajectory,
                                     const std_msgs::Header& header) {
      trajectory_msgs::JointTrajectory trajectory = best_full_body_trajectory.getJointTrajectory();
      trajectory.header = header;

      best_full_body_trajectory_publisher_.publish(trajectory);
  };

  ros::Publisher all_explored_publisher_;
  void publishAllExplored(const std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored,
                          const std_msgs::Header& header) {
    if (all_explored != nullptr) {
        return;
    }

    rmc_control_msgs::JointTrajectories trajectories_msg;
    trajectories_msg.header = header;

    for (const auto& trajectory : *all_explored) {
        trajectories_msg.trajectories.push_back(trajectory.getJointTrajectory());
    }

    all_explored_publisher_.publish(trajectories_msg);
  };

  ros::Publisher POI_path_tracking_publisher_;
  void publishPOIPathTracking() {
      if (parameters_->perception_path_tracking_bias > 0.0) {

          POI_path_tracking_publisher_.publish(pa_trajectory_planner_->getPerceptionTrackedPoint());
      }
  }

  std::unique_ptr<FullBodyTrajectoryVisualizer> full_body_trajectory_visualizer_;

  ros::Publisher best_full_body_trajectory_marker_publisher_;
  void publishBestFullBodyTrajectoryMarker(const FullBodyTrajectory& best_full_body_trajectory,
                                           const std_msgs::Header& header) {
      best_full_body_trajectory_marker_publisher_.publish(
              full_body_trajectory_visualizer_->getVisualization(best_full_body_trajectory, header));
  };
  void publishDeletedBestFullBodyTrajectoryMarker() {
      best_full_body_trajectory_marker_publisher_.publish(
              full_body_trajectory_visualizer_->getDeletedVisualization());
  };

  ros::Publisher all_explored_marker_publisher_;
  int previous_all_explored_marker_array_max_id = -1;
  void publishAllExploredMarkers(const std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored,
                                 const std_msgs::Header& header = std_msgs::Header()) {
    all_explored_marker_publisher_.publish(
            full_body_trajectory_visualizer_->getVisualization(all_explored,
                                                               header,
                                                               previous_all_explored_marker_array_max_id));
      previous_all_explored_marker_array_max_id = static_cast<int>(all_explored->size()) - 1;
  };
  void publishDeletedAllExploredMarkers() {
      all_explored_marker_publisher_.publish(
              full_body_trajectory_visualizer_->getDeletedVisualization(0, previous_all_explored_marker_array_max_id));
      previous_all_explored_marker_array_max_id = -1;
  };

  ///< @brief The map grid visualizer for outputting the potential field generated by the cost function
  MapGridVisualizerROS map_viz_;

  void reconfigureRequest(PATrajectoryPlannerROSConfig &config, uint32_t level) {
      boost::mutex::scoped_lock lock(parameter_mutex_);

      palp_trajectory_planning::costmap_2d::Costmap2DROSConfig costmap_2d_ros_config;
      palp_trajectory_planning::costmap_2d::getConfig(config, costmap_2d_ros_config);
      costmap_ros_->reconfigure(costmap_2d_ros_config);

      FeatureMap3DROSConfig feature_map_3d_ros_config;
      populateFeatureMap3DROSConfig(config, feature_map_3d_ros_config);
      feature_map_3d_ros_->reconfigure(feature_map_3d_ros_config);

      PATrajectoryPlannerConfig pa_trajectory_planner_config;
      populatePATrajectoryPlannerConfig(config, pa_trajectory_planner_config);
      pa_trajectory_planner_->reconfigureRequest(pa_trajectory_planner_config);

      LocalPlannerUtilROSConfig local_planner_util_ros_config;
      populateLocalPlannerUtilROSConfig(config, local_planner_util_ros_config);
      local_planner_util_ros_->reconfigureRequest(local_planner_util_ros_config);

      OdometryHelperROSConfig odometry_helper_ros_config;
      populateOdometryHelperROSConfig(config, odometry_helper_ros_config);
      odometry_helper_ros_->reconfigureRequest(odometry_helper_ros_config);
      pan_tilt_odometry_helper_ros_.reconfigureRequest(odometry_helper_ros_config);

      velocity_command_low_pass_filter.setLowPassConstant(config.velocity_command_lp_alpha);

      FullBodyTrajectoryVisualizerConfig full_body_trajectory_visualizer_config;
      populateFullBodyTrajectoryVisualizerConfig(config, full_body_trajectory_visualizer_config);
      full_body_trajectory_visualizer_->reconfigureRequest(full_body_trajectory_visualizer_config);

      parameters_->fromConfig(config);

      ROS_INFO_STREAM("Parameters updated:\n" << *parameters_);
  }

  std::shared_ptr<dynamic_reconfigure::Server<PATrajectoryPlannerROSConfig>> reconfig_server_;
  mutable boost::mutex parameter_mutex_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
