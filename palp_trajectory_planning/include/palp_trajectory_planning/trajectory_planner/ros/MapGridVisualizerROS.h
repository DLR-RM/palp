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

#pragma once

#include <memory>

#include <ros/ros.h>

#include <palp_trajectory_planning/trajectory_planner/ros/LocalPlannerUtilROS.h>
#include <palp_trajectory_planning/trajectory_planner/map_grid.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

class MapGridVisualizerROS {
public:
    using CostFunction = boost::function<bool (int cx,
                                               int cy,
                                               float &path_cost,
                                               float &goal_cost,
                                               float &occ_cost,
                                               float &total_cost)>;

    MapGridVisualizerROS() = default;

    // TODO add checks if MapGridVisualizerROS is already initialized.
    /**
      * @brief Initializes the MapGridVisualizerROS
      * @param cost_map_ros
      * @param cost_function The function to use to compute the cost values to be inserted into each point in the output
      * PointCloud as well as whether to include a given point or not
      */
    void initialize(ros::NodeHandle node_handle,
                    std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros,
                    CostFunction cost_function);

    void publishCostCloud();

    uint32_t getNumberOfSubscribers();

private:
    std::shared_ptr<LocalPlannerUtilROS> local_planner_util_ros_;
    CostFunction cost_function_;
    ros::Publisher pub_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
