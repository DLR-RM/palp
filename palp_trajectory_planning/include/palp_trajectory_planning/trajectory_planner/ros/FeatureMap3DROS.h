//
// Created by fisc_m7 on 12/20/23.
//

#pragma once

// std
#include <memory>
#include <mutex>

// boost
#include <boost/thread.hpp>

// ros
#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/PoseStamped.h>
#include <pcl_ros/transforms.h>

// tf2
#include "tf2_ros/buffer.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"
#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/FeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/OccupancyFeatureMap3D.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"
#include "palp_trajectory_planning/trajectory_planner/ros/utilROS.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

/** @brief A ROS wrapper for a 3D FeatureMap. Handles subscribing to
 * topics that provide observations about features.*/
class FeatureMap3DROS
{
public:
  /**
   * @brief Constructor for the wrapper
   * @param node_handle
   * @param tf_buffer A pointer to a tf2_ros::Bufer
   */
  FeatureMap3DROS(ros::NodeHandle node_handle,
                  std::shared_ptr<tf2_ros::Buffer> tf_buffer) :
                  tf_buffer_(tf_buffer),
                  last_update_(0.0),
                  parameters_(std::make_shared<FeatureMap3DROSParameters>(ros::NodeHandle{"~"})),
                  camera_info_(getCameraInfo(node_handle)) {
      ROS_INFO_STREAM("Initializing FeatureMap3DROS ...");
      parameters_->fromParamServer();

      transform_robot_frame_to_tcp_base_frame_ = getTransformRobotFrameToTCPBaseFrame(tf_buffer,
                                                   parameters_->tcp_base_frame,
                                                   parameters_->robot_frame,
                                                   ros::Duration(parameters_->waitForTransform_timeout));

      feature_map_ = std::make_shared<OccupancyFeatureMap3D>(camera_info_,
                                                             transform_robot_frame_to_tcp_base_frame_,
                                                             parameters_->voxel_size,
                                                             octomath::Vector3(0, 0, 0),
                                                             octomath::Vector3(1, 1, 1) *
                                                             std::numeric_limits<float>::infinity(),
                                                             parameters_->nth_pixel,
                                                             0.5);

      subscriber_features_ =
              node_handle.subscribe("pan_tilt_camera/left/corner_positions", 1, &FeatureMap3DROS::featuresMsgCallback, this);

      publisher_feature_map_3D_ = node_handle.advertise<sensor_msgs::PointCloud2>("feature_map", 1);
      publisher_prepared_feature_map_3D_ = node_handle.advertise<sensor_msgs::PointCloud2>("prepared_features", 1);

      ROS_INFO_STREAM("Finished initializing FeatureMap3DROS.");
  };

  ~FeatureMap3DROS() = default;

  std::shared_ptr<FeatureMap3D> getFeatureMap() {
      return feature_map_;
  }

  void setPosition(const geometry_msgs::Point& position) {
      if (parameters_->max_feature_map_displacement >= 0.0 &&
         (feature_map_->getPosition() -
              octomath::Vector3(static_cast<float>(position.x),
                                static_cast<float>(position.y),
                                static_cast<float>(position.z))).norm_sq() >= parameters_->max_feature_map_displacement) {
          const std::lock_guard<std::mutex> lock(feature_map_mutex_);
          feature_map_->setPosition(position);
      }
  }

  void setCurrentPosition() {
      geometry_msgs::TransformStamped transform_map_frame_to_robot_frame;
      if (!tf2_ros_helpers::lookupTransform(parameters_->robot_frame, parameters_->global_frame, ros::Time(),
                                            ros::Duration(parameters_->waitForTransform_timeout), *tf_buffer_,
                                            transform_map_frame_to_robot_frame)) {
          return;
      }

      const auto robot_position_in_global_frame =
              tf2_helpers::getPoseOfTargetFrameInSourceFrame(transform_map_frame_to_robot_frame);

      setPosition(robot_position_in_global_frame.pose.position);
  }

  void prepareFeatures(
          const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_global_frame) {
      const std::lock_guard<std::mutex> lock(feature_map_mutex_);
      feature_map_->prepareFeatures(joint_trajectory_point_in_global_frame);
      ROS_DEBUG_STREAM("Prepared feature map has size " << feature_map_->getNumberOfPreparedFeatures() <<
                       " of total " << feature_map_->getNumberOfFeatures() << " features in feature map." );
  }

  void publishFeatureMap3D() {
      if (publisher_feature_map_3D_.getNumSubscribers() > 0) {
          sensor_msgs::PointCloud2 feature_map;
          {
              const std::lock_guard<std::mutex> lock(feature_map_mutex_);
              feature_map_->getFeatures(feature_map);
          }

          feature_map.header.frame_id = getFeatureMapFrameID();

          publisher_feature_map_3D_.publish(feature_map);
      }
  }

  void publishPreparedFeatureMap3D() {
      if (publisher_prepared_feature_map_3D_.getNumSubscribers() > 0) {
          sensor_msgs::PointCloud2 prepared_feature_map;
          {
              const std::lock_guard<std::mutex> lock(feature_map_mutex_);
              feature_map_->getPreparedFeatures(prepared_feature_map);
          }

          prepared_feature_map.header.frame_id = getFeatureMapFrameID();

          publisher_prepared_feature_map_3D_.publish(prepared_feature_map);
      }
  }

  //! time stamp of the last features message.
  ros::Time getTimeOfLastUpdate() const {
      const std::lock_guard<std::mutex> lock(feature_map_mutex_);
      return last_update_;
  }

  //! returns true if FeatureMap data has been set once after initialization
  bool isDataAvailable() const {
      const std::lock_guard<std::mutex> lock(feature_map_mutex_);
      return !last_update_.isZero();
  }

  //! returns true if new FeatureMap data has been set
  bool isNewDataAvailable(const ros::Time& stamp) const {
      const std::lock_guard<std::mutex> lock(feature_map_mutex_);
      return last_update_ > stamp;
  }

  /**
   * @brief  Returns the global frame of the feature map
   * @return The global frame of the feature map
   */
  std::string getFeatureMapFrameID() {
      return parameters_->global_frame;
  }

  /**
   * @brief Callback for dynamically setting reconfigurable parameters.
   */
  void reconfigure(FeatureMap3DROSConfig& config, uint32_t level=0) {
      std::lock_guard<std::mutex> lock(feature_map_mutex_);

      parameters_->fromConfig(config);

      palp_trajectory_planning::trajectory_planner::FeatureMap3DConfig feature_map_3d_config;
      palp_trajectory_planning::trajectory_planner::populateFeatureMap3DConfig(config, feature_map_3d_config);

      feature_map_->reconfigureRequest(feature_map_3d_config);
  }

private:
    void featuresMsgCallback(const sensor_msgs::PointCloud2& message) {
      if (feature_map_ == nullptr) {
          return;
      }

      geometry_msgs::TransformStamped transform_message_frame_to_global_frame;
      if (!tf2_ros_helpers::lookupTransform(parameters_->global_frame, message.header.frame_id, ros::Time(),
                                           ros::Duration(parameters_->waitForTransform_timeout), *tf_buffer_,
                                               transform_message_frame_to_global_frame)) {
          return;
      }

      pcl::PointCloud<pcl::PointXYZ> point_cloud;
      pcl::fromROSMsg(message, point_cloud);

      pcl::PointCloud<pcl::PointXYZ> transformed_point_cloud;
      pcl_ros::transformPointCloud(point_cloud,
                                   transformed_point_cloud,
                                   transform_message_frame_to_global_frame.transform);

      pcl::PointCloud<Feature3D> intensity_point_cloud;
      for (const auto& point : transformed_point_cloud) {
          intensity_point_cloud.push_back({point.x, point.y, point.z, 1.f});
      }

      const std::lock_guard<std::mutex> lock(feature_map_mutex_);
      feature_map_->addFeatures(intensity_point_cloud.points);
      last_update_ = message.header.stamp;
    }

    // don't change the order of these private members as it will break the initialization
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame_;
    std::shared_ptr<FeatureMap3DROSParameters> parameters_;
    const sensor_msgs::CameraInfo camera_info_;
    std::shared_ptr<OccupancyFeatureMap3D> feature_map_;

    //! subscriber to "features" topic
    ros::Subscriber subscriber_features_;
    //! publisher feature_map topic
    ros::Publisher publisher_feature_map_3D_;
    //! publisher prepared_feature_map topic
    ros::Publisher publisher_prepared_feature_map_3D_;

    ros::Time last_update_;
    mutable std::mutex feature_map_mutex_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
