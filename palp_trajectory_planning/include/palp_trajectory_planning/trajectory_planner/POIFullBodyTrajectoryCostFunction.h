//
// Created by fisc_m7 on 1/10/23.
//

#pragma once

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryCostFunction.h"

// ROS
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/TransformStamped.h"
#include "sensor_msgs/CameraInfo.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class POIFullBodyTrajectoryCostFunction
 */
class POIFullBodyTrajectoryCostFunction : public FullBodyTrajectoryCostFunction {
public:
  /**
   * @brief Constructor
   * @param transform_robot_frame_to_tcp_base_frame The static transform from robot frame to tool center base frame
   */
  explicit POIFullBodyTrajectoryCostFunction(
          const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) :
          transform_robot_frame_to_tcp_base_frame_(transform_robot_frame_to_tcp_base_frame) {}

  std::string getName() const override {
      return "POIFullBodyTrajectoryCostFunction";
  };

  ~POIFullBodyTrajectoryCostFunction() override = default;

  void reconfigureRequest(const PanTiltConfig& config) {
      config_ = config;
      setScale(config.poi_bias);
  }

  /**
   * @brief Set the POI (point of interest)
   * @param POI point of interest provided in the same frame (local map) as the full body trajectory
   */
  void prepare(const geometry_msgs::PoseStamped& poi) { poi_pose_in_local_frame_ = poi; }

  geometry_msgs::PoseStamped getPOI() const { return poi_pose_in_local_frame_; }

  bool isPOIValid() const {
      return (!std::isnan(poi_pose_in_local_frame_.pose.position.x) &&
              !std::isinf(poi_pose_in_local_frame_.pose.position.x) &&
              !std::isnan(poi_pose_in_local_frame_.pose.position.y) &&
              !std::isinf(poi_pose_in_local_frame_.pose.position.y) &&
              !std::isnan(poi_pose_in_local_frame_.pose.position.z) &&
              !std::isinf(poi_pose_in_local_frame_.pose.position.z));
  }

  /**
   * @brief Scores the full body trajectory
   * @param traj full body trajectory provided in the same frame (local map) as the POI
   * @return
   */
  double scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const override;

private:
  geometry_msgs::PoseStamped getPOIInTCPBaseFrame(const geometry_msgs::PoseStamped& robot_pose_in_local_frame) const;

  geometry_msgs::PoseStamped poi_pose_in_local_frame_;
  const geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame_;
  PanTiltConfig config_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
