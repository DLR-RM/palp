#include "palp_trajectory_planning/tf2_helpers/tf2_ros_helpers.h"

namespace tf2_ros_helpers
{
    bool lookupTransform(const std::string& target_frame,
                         const std::string& source_frame,
                         const ros::Time& time,
                         const ros::Duration& timeout,
                         const tf2_ros::Buffer& tf_buffer,
                         geometry_msgs::TransformStamped& transform_source_frame_to_target_frame) {
        try {
            transform_source_frame_to_target_frame =
                                                tf_buffer.lookupTransform(target_frame, source_frame, time, timeout);
            return true;
        }
        catch(tf2::LookupException& ex) {
            ROS_ERROR_STREAM("Could not look up transform " << source_frame << " to " << target_frame << "\n");
            ROS_ERROR_STREAM("No Transform available Error: " << ex.what() << "\n");
            return false;
        }
        catch(tf2::ConnectivityException& ex) {
            ROS_ERROR_STREAM("Could not look up transform " << source_frame << " to " << target_frame << "\n");
            ROS_ERROR_STREAM("Connectivity Error: " << ex.what() << "\n");
            return false;
        }
        catch(tf2::ExtrapolationException& ex) {
            ROS_ERROR_STREAM("Could not look up transform " << source_frame << " to " << target_frame << "\n");
            ROS_ERROR_STREAM("Extrapolation Error: " << ex.what() << "\n");
            return false;
        }
        catch(tf2::InvalidArgumentException& ex) {
            ROS_ERROR_STREAM("Could not look up transform " << source_frame << " to " << target_frame << "\n");
            ROS_ERROR_STREAM("Invalid Argument Error: " << ex.what() << "\n");
            return false;
        }
    }
} // namespace tf2_ros_helpers
