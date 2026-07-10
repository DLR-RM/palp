//
// Created by fisc_m7 on 9/8/22.
//

#ifndef PALP_TRAJECTORY_PLANNING_COSTMAP2DROSPARAMETERSANDCONFIG_H
#define PALP_TRAJECTORY_PLANNING_COSTMAP2DROSPARAMETERSANDCONFIG_H

#include "palp_trajectory_planning/Costmap2DROSConfig.h"
#include "palp_trajectory_planning/Costmap2DROSParameters.h"
#include "palp_trajectory_planning/DWAPlannerROSConfig.h"

namespace palp_trajectory_planning {
namespace costmap_2d {

using palp_trajectory_planning::Costmap2DROSConfig;
using palp_trajectory_planning::Costmap2DROSParameters;

template<class T>
inline void getConfig(const T& parent_config,
                      Costmap2DROSConfig& costmap_2d_ros_config) {
    costmap_2d_ros_config.footprint = parent_config.footprint;
    costmap_2d_ros_config.footprint_padding = parent_config.footprint_padding;
    costmap_2d_ros_config.global_frame = parent_config.global_frame;
    costmap_2d_ros_config.robot_frame = parent_config.robot_frame;
    costmap_2d_ros_config.waitForTransform_timeout = parent_config.waitForTransform_timeout;
}

}  // end namespace costmap_2d
}  // end namespace palp_trajectory_planning

#endif //PALP_TRAJECTORY_PLANNING_COSTMAP2DROSPARAMETERSANDCONFIG_H
