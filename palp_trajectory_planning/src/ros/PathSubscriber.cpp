//
// Created by fisc_m7 on 6/29/23.
//

#include "palp_trajectory_planning/trajectory_planner/ros/PathSubscriber.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

PathSubscriber::PathSubscriber(ros::NodeHandle node_handle) :
    last_update_(0.0),
    subscriber_path_(node_handle.subscribe("plan", 1, &PathSubscriber::pathMsgCallback, this)) {}

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning