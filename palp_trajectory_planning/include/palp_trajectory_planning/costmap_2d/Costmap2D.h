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

// ROS
#include "ros/ros.h"

// grid_map
#include "grid_map_core/grid_map_core.hpp"
#include "grid_map_msgs/GridMap.h"
#include "grid_map_ros/GridMapRosConverter.hpp"

// rmc_local_mapping
#include "rmc_local_mapping/cost_values.h"

// costmap_2d
#include "cost_values.h"
#include "grid_map_layers.h"

namespace palp_trajectory_planning {
namespace costmap_2d {

/**
 * @class Costmap2D
 * @brief A 2D costmap provides a mapping between points in the world and their associated "costs".
 */
class Costmap2D
{
public:
  /**
   * @brief  Constructor for a costmap
   */
  Costmap2D(): grid_map_(), stamp_(0.0) {};

  /**
   * @brief  Constructor for a costmap
   * @param  gridmap The underlying data storage
   */
  Costmap2D(const grid_map::GridMap& grid_map, ros::Time stamp): grid_map_(grid_map), stamp_(stamp) {};

  /**
   * @brief returns an CmapData whose cmap array is filled with the cost values
   * @return returns CMapData
   */
  bool setGridMapFromMsg(const grid_map_msgs::GridMap& message) {
      bool conversion_success = grid_map::GridMapRosConverter::fromMessage(message, grid_map_);
      if (conversion_success) {
          stamp_ = message.info.header.stamp;
      } else {
          ROS_INFO("Failed to convert message to GridMap.");
      }

      return conversion_success;
  }

  /**
   * @brief  Get the cost of a cell in the costmap
   * @param mx The x coordinate of the cell
   * @param my The y coordinate of the cell
   * @return The cost of the cell
   */
  unsigned char getCost(unsigned int mx, unsigned int my) const {
      grid_map::Index index(mx, my);
      const auto& value_at_index = grid_map_.at(SINGLE_COST_LAYER_NAME, index);

      if (rmc_local_mapping::isValueEqualToLethalObstacle(value_at_index) ||
          rmc_local_mapping::isValueEqualToInscribedInflatedObstacle(value_at_index)) {
          return LETHAL_OBSTACLE;
      } else if (rmc_local_mapping::isValueEqualToNoInformation(value_at_index)) {
          return FREE_SPACE;
      } else {
          return FREE_SPACE;
      }
  };

    /**
   * @brief  Get the cost of a cell in the costmap
   * @param mx The x coordinate of the cell
   * @param my The y coordinate of the cell
   * @param The cost of the cell
   */
   void getCost(unsigned int mx, unsigned int my, float& cost) const {
        grid_map::Index index(mx, my);
        cost = grid_map_.at(SINGLE_COST_LAYER_NAME, index);
        cost = rmc_local_mapping::isValueEqualToNoInformation(cost) ? 0.0 : cost;
    };

  /**
   * @brief  Convert from map coordinates to world coordinates
   * @param  mx The x map coordinate
   * @param  my The y map coordinate
   * @param  wx Will be set to the associated world x coordinate
   * @param  wy Will be set to the associated world y coordinate
   */
  void mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy) const {
      grid_map::Position coordinate;
      grid_map_.getPosition(grid_map::Index(mx, my), coordinate);
      wx = coordinate.x();
      wy = coordinate.y();
  };

  /**
   * @brief  Convert from world coordinates to map coordinates
   * @param  wx The x world coordinate
   * @param  wy The y world coordinate
   * @param  mx Will be set to the associated map x coordinate
   * @param  my Will be set to the associated map y coordinate
   * @return True if the conversion was successful (legal bounds) false otherwise
   */
  bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my) const {
      grid_map::Index index;
      if (!grid_map_.getIndex(grid_map::Position(wx, wy), index))
          return false;

      //TODO this is a bug in grid_map. The index should always be within the map, but rounding may lead to
      //faulty results. Thus we check explicitly here.
      if (!grid_map::checkIfIndexInRange(index, grid_map_.getSize())) {
          return false;
      }

      mx = index.x();
      my = index.y();

      return true;
  };

  /**
   * @brief  Accessor for the x size of the costmap in cells
   * @return The x size of the costmap
   */
  unsigned int getSizeInCellsX() const {
    return grid_map_.getSize().x();
  };

  /**
   * @brief  Accessor for the y size of the costmap in cells
   * @return The y size of the costmap
   */
  unsigned int getSizeInCellsY() const {
      return grid_map_.getSize().y();
  }

  /**
   * @brief  Accessor for the resolution of the costmap
   * @return The resolution of the costmap
   */
  double getResolution() const {
      return grid_map_.getResolution();
  }

  ros::Time getStamp() const {
      return stamp_;
  }

  bool isOlder(const ros::Time& stamp){
      return stamp_ < stamp;
  }

private:
    grid_map::GridMap grid_map_;
    ros::Time stamp_;
};

}  // end namespace costmap_2d
}  // end namespace palp_trajectory_planning
