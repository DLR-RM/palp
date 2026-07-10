//
// Created by fisc_m7 on 3/24/23.
//

// Eigen
#include "Eigen/Eigen"

// PCL
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "pcl/point_types.h"
#pragma GCC diagnostic pop

#pragma once

namespace palp_trajectory_planning {
namespace trajectory_planner {

using Feature3D = pcl::PointXYZI;

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning