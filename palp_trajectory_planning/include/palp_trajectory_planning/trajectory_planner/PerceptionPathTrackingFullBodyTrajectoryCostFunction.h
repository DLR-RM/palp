//
// Created by fisc_m7 on 1/10/23.
//

#pragma once

#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryCostFunction.h"

// Boost
#include "boost/range/irange.hpp"

// ROS
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/TransformStamped.h"
#include "sensor_msgs/CameraInfo.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/goal_functions.h"
#include "palp_trajectory_planning/trajectory_planner/POIFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
 * @class PerceptionPathTrackingFullBodyTrajectoryCostFunction
 */
class PerceptionPathTrackingFullBodyTrajectoryCostFunction : public FullBodyTrajectoryCostFunction {
public:
  /**
   * @brief Constructor
   * @param transform_robot_frame_to_tcp_base_frame The static transform from robot frame to tool center base frame
   */
  explicit PerceptionPathTrackingFullBodyTrajectoryCostFunction(
          const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) :
          poi_cost_(transform_robot_frame_to_tcp_base_frame) {
  }

  std::string getName() const override {
      return "PerceptionPathTrackingFullBodyTrajectoryCostFunction";
  };

  ~PerceptionPathTrackingFullBodyTrajectoryCostFunction() override = default;

  void reconfigureRequest(const PanTiltConfig& config) {
      config_ = config;
      // we propate the scale to poi_cost_ since it is used in scoreTrajectory
      // we set it here purely for introspection during debugging
      this->setScale(config_.perception_path_tracking_bias);
      poi_cost_.setScale(config_.perception_path_tracking_bias);
  }

  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan_in_local_frame) {
      plan_in_local_frame_ = plan_in_local_frame;

      return true;
  }

  void prepare(const geometry_msgs::PoseStamped& robot_pose_in_local_frame) {
      geometry_msgs::PoseStamped poi_along_path_in_local_frame;
      if (getPoseAlongPath(plan_in_local_frame_,
                            robot_pose_in_local_frame,
                            config_.perception_path_tracking_look_ahead_distance,
                            poi_along_path_in_local_frame)) {
          poi_cost_.prepare(poi_along_path_in_local_frame);
      } else {
          // if we can't track the path anymore, we signal to return cost 0
          geometry_msgs::PoseStamped nan;
          nan.pose.position.x = std::numeric_limits<float>::quiet_NaN();
          nan.pose.position.y = std::numeric_limits<float>::quiet_NaN();
          nan.pose.position.z = std::numeric_limits<float>::quiet_NaN();
          poi_cost_.prepare(nan);
      }
  }

  //TODO return PointStamped (a point and not pose is tracked)
  geometry_msgs::PoseStamped getTrackedPOI() const { return poi_cost_.getPOI(); }

  /**
   * @brief Scores the full body trajectory
   * @param traj full body trajectory provided in the same frame the path
   * @return
   */
  double scoreFullBodyTrajectory(FullBodyTrajectory& full_body_trajectory) const override {
    if (poi_cost_.getScale() == 0) {
        return 0.0;
    }

    return poi_cost_.scoreFullBodyTrajectory(full_body_trajectory);
  }

private:
  std::vector<geometry_msgs::PoseStamped> plan_in_local_frame_;
  POIFullBodyTrajectoryCostFunction poi_cost_;
  PanTiltConfig config_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
