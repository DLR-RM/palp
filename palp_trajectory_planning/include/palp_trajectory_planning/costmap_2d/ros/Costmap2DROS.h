/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Eitan Marder-Eppstein
 *         David V. Lu!!
 *********************************************************************/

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

// tf2
#include "tf2_ros/buffer.h"

// tf2_helpers
#include "palp_trajectory_planning/tf2_helpers/tf2_helpers.h"
#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

// costmap_2d
#include <palp_trajectory_planning/costmap_2d/ros/Costmap2DROSParametersAndConfig.h>
#include <palp_trajectory_planning/costmap_2d/Costmap2D.h>
#include <palp_trajectory_planning/costmap_2d/footprint.h>

namespace palp_trajectory_planning {
namespace costmap_2d {

/** @brief A ROS wrapper for a 2D Costmap. Handles subscribing to
 * topics that provide observations about obstacles in either the form
 * of PointCloud or LaserScan messages. */
class Costmap2DROS
{
public:
  /**
   * @brief  Constructor for the wrapper
   * @param node_handle
   * @param tf_buffer A pointer to a tf2_ros::Bufer
   */
  Costmap2DROS(ros::NodeHandle node_handle,
               std::shared_ptr<tf2_ros::Buffer> tf_buffer) :
               tf_buffer_(tf_buffer),
               parameters_(std::make_shared<Costmap2DROSParameters>(ros::NodeHandle{"~"})),
               costmap_(std::make_shared<Costmap2D>()),
               last_update_(0.0) {
      ROS_INFO_STREAM("Initializing Costmap2DROS ...");
      parameters_->fromParamServer();

      subscriber_costmap_ =
              node_handle.subscribe("local_costmap", 1, &Costmap2DROS::costmapMsgCallback, this);

      std::vector<geometry_msgs::Point> footprint;
      makeFootprintFromString(parameters_->footprint, footprint);
      setUnpaddedRobotFootprint(footprint);

      ROS_INFO_STREAM("Finished initializing Costmap2DROS.");
  };

  ~Costmap2DROS() = default;

  /**
   * @brief Returns a copy of the costmap
   */
  Costmap2D getCostmap() const {
      const std::lock_guard<std::mutex> lock(grid_map_mutex_);
      return {*costmap_};
  };

  //! time stamp of the last GridMap message.
  ros::Time getTimeOfLastUpdate() const {
      const std::lock_guard<std::mutex> lock(grid_map_mutex_);
      return last_update_;
  }

  //! returns true if GridMap data has been set once after initialization
  bool isDataAvailable() const {
      const std::lock_guard<std::mutex> lock(grid_map_mutex_);
      return !last_update_.isZero();
  }

  //! returns true if new GridMap data has been set
  bool isNewDataAvailable(const ros::Time& stamp) const {
      const std::lock_guard<std::mutex> lock(grid_map_mutex_);
      return last_update_ > stamp;
  }

  /**
   * @brief  Returns the global frame of the costmap
   * @return The global frame of the costmap
   */
  std::string getGlobalFrameID()
    {
      return parameters_->global_frame;
    }

  /**
   * @brief  Returns the local frame of the costmap
   * @return The local frame of the costmap
   */
  std::string getBaseFrameID()
    {
      return parameters_->robot_frame;
    }

  /** @brief Return the current footprint of the robot as a vector of points.
   *
   * This version of the footprint is padded by the footprint_padding_
   * distance, set in the rosparam "footprint_padding".
   *
   * The footprint initially comes from the rosparam "footprint" but
   * can be overwritten by dynamic reconfigureRequest.
   */
  std::vector<geometry_msgs::Point> getRobotFootprint()
  {
    return padded_footprint_;
  }

  /**
   * @brief Callback for dynamically setting reconfigurable parameters.
   */
  void reconfigure(Costmap2DROSConfig& config) {
      parameters_->fromConfig(config);

      std::vector<geometry_msgs::Point> footprint;
      makeFootprintFromString(parameters_->footprint, footprint);
      setUnpaddedRobotFootprint(footprint);
  };

private:
  void costmapMsgCallback(const grid_map_msgs::GridMap &message) {
      const std::lock_guard<std::mutex> lock(grid_map_mutex_);
      costmap_->setGridMapFromMsg(message);
      last_update_ = message.info.header.stamp;
  }

  void setUnpaddedRobotFootprint(const std::vector<geometry_msgs::Point>& points)
  {
      padded_footprint_ = points;
      padFootprint(padded_footprint_, parameters_->footprint_padding);
  }

  std::shared_ptr<Costmap2D> costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  //! subscriber to "costmap" topic
  ros::Subscriber subscriber_costmap_;
  ros::Time last_update_;
  mutable std::mutex grid_map_mutex_;

  std::shared_ptr<Costmap2DROSParameters> parameters_;

  // remove this as we have the same information in parameters_
  std::vector<geometry_msgs::Point> padded_footprint_;
};

}  // namespace costmap_2d
}  // namespace palp_trajectory_planning
