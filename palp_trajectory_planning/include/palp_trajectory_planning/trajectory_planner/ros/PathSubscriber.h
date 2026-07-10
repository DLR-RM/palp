//
// Created by fisc_m7 on 6/29/23.
//

#pragma once

// std
#include <mutex>

// ROS
#include "nav_msgs/Path.h"
#include "ros/ros.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class PathSubscriber {
public:
    PathSubscriber(ros::NodeHandle node_handle);

    ~PathSubscriber() = default;

    nav_msgs::Path getPath() {
        const std::lock_guard<std::mutex> lock(path_mutex_);
        return path_;
    }

    //! returns true if path data has been set once after initialization
    bool isDataAvailable() const {
        const std::lock_guard<std::mutex> lock(path_mutex_);
        return !last_update_.isZero();
    }

    //! returns true if new path data has been set
    bool isNewDataAvailable(const ros::Time& stamp) const {
        const std::lock_guard<std::mutex> lock(path_mutex_);
        return last_update_ > stamp;
    }

private:
    void pathMsgCallback(const nav_msgs::Path& message) {
        const std::lock_guard<std::mutex> lock(path_mutex_);
        path_ = message;
        last_update_ = message.header.stamp;
    }

    ros::Subscriber subscriber_path_;
    ros::Time last_update_;
    mutable std::mutex path_mutex_;
    nav_msgs::Path path_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning