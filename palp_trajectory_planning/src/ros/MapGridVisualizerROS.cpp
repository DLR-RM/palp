/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Eric Perko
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
 *   * Neither the name of Eric Perko nor the names of its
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
 *********************************************************************/

#include <palp_trajectory_planning/trajectory_planner/ros/MapGridVisualizerROS.h>

#include <vector>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

void MapGridVisualizerROS::initialize(ros::NodeHandle node_handle,
                                      std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros,
                                      CostFunction cost_function) {
local_planner_util_ros_ = local_planner_util_ros;
cost_function_ = cost_function;
pub_ = node_handle.advertise<sensor_msgs::PointCloud2>("cost_cloud", 1);
}

void MapGridVisualizerROS::publishCostCloud() {
if (getNumberOfSubscribers() <= 0) {
    return;
}
sensor_msgs::PointCloud2 cost_cloud;
cost_cloud.header.frame_id = local_planner_util_ros_->getGlobalFrameID();
cost_cloud.header.stamp = ros::Time::now();

sensor_msgs::PointCloud2Modifier cloud_mod(cost_cloud);
cloud_mod.setPointCloud2Fields(7, "x", 1, sensor_msgs::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::PointField::FLOAT32,
                                  "path_cost", 1, sensor_msgs::PointField::FLOAT32,
                                  "goal_cost", 1, sensor_msgs::PointField::FLOAT32,
                                  "occ_cost", 1, sensor_msgs::PointField::FLOAT32,
                                  "total_cost", 1, sensor_msgs::PointField::FLOAT32);

unsigned int x_size = local_planner_util_ros_->getCostmap()->getSizeInCellsX();
unsigned int y_size = local_planner_util_ros_->getCostmap()->getSizeInCellsY();
double z_coord = 0.0;
double x_coord, y_coord;

cloud_mod.resize(x_size * y_size);
sensor_msgs::PointCloud2Iterator<float> iter_x(cost_cloud, "x");

float path_cost, goal_cost, occ_cost, total_cost;
for (unsigned int cx = 0; cx < x_size; cx++) {
  for (unsigned int cy = 0; cy < y_size; cy++) {
    local_planner_util_ros_->getCostmap()->mapToWorld(cx, cy, x_coord, y_coord);
    if (cost_function_(cx, cy, path_cost, goal_cost, occ_cost, total_cost)) {
      iter_x[0] = x_coord;
      iter_x[1] = y_coord;
      iter_x[2] = z_coord;
      iter_x[3] = path_cost;
      iter_x[4] = goal_cost;
      iter_x[5] = occ_cost;
      iter_x[6] = total_cost;
      ++iter_x;
    }
  }
}
pub_.publish(cost_cloud);
ROS_DEBUG("Cost PointCloud published");
}

uint32_t MapGridVisualizerROS::getNumberOfSubscribers() {
  return pub_.getNumSubscribers();
}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
