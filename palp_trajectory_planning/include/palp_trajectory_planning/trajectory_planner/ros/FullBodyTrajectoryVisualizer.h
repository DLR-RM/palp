//
// Created by fisc_m7 on 1/11/24.
//

#pragma once

// std
#include <algorithm>

// OpenCV
#include <opencv2/opencv.hpp>

// ROS
#include "visualization_msgs/Marker.h"
#include "visualization_msgs/MarkerArray.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"
#include "palp_trajectory_planning/trajectory_planner/visibility_functions.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

namespace visualizers {

inline std_msgs::ColorRGBA Pink() {
    std_msgs::ColorRGBA pink;
    pink.r = 1.0;
    pink.g = 0.0;
    pink.b = 1.0;
    pink.a = 1.0;

    return pink;
}

inline std_msgs::ColorRGBA LightGrey() {
    std_msgs::ColorRGBA grey;
    const float grey_value = 0.5;
    grey.r = grey_value;
    grey.g = grey_value;
    grey.b = grey_value;
    grey.a = 1.0;

    return grey;
}

inline std_msgs::ColorRGBA rgba_to_color(const std::vector<double>& rgba) {
    std_msgs::ColorRGBA color;
    color.r = static_cast<float>(rgba.at(0));
    color.g = static_cast<float>(rgba.at(1));
    color.b = static_cast<float>(rgba.at(2));
    color.a = static_cast<float>(rgba.at(3));

    return color;
}

std_msgs::ColorRGBA valueToHSV(const float& value, const float& min_val, const float& max_val) {
    float normalized_value = std::max(0.0f, std::min(1.0f, (value - min_val) / (max_val - min_val)));

    cv::Scalar startColor(150, 255, 255); // Pink in HSV
    cv::Scalar endColor(90, 255, 255); // Turquoise in HSV
    cv::Scalar hsvColor = startColor + (endColor - startColor) * normalized_value;

    cv::Mat rgbColor;
    cv::cvtColor(cv::Mat(1, 1, CV_8UC3, hsvColor), rgbColor, cv::COLOR_HSV2RGB);

    std_msgs::ColorRGBA color;
    color.r = rgbColor.at<cv::Vec3b>(0, 0)[0] / 255.0;
    color.g = rgbColor.at<cv::Vec3b>(0, 0)[1] / 255.0;
    color.b = rgbColor.at<cv::Vec3b>(0, 0)[2] / 255.0;
    color.a = 1.0;

    return color;
}

void getMinMaxCosts(const std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored,
                    double& min_cost,
                    double& max_cost) {
    if (nullptr == all_explored || all_explored->empty()) {
        min_cost = std::numeric_limits<double>::quiet_NaN();
        max_cost = std::numeric_limits<double>::quiet_NaN();

        return;
    }

    auto min_cost_trajectory = std::min_element(all_explored->begin(),
                                                all_explored->end(),
                                                 [](const FullBodyTrajectory& a, const FullBodyTrajectory& b) {
        if (!a.isValid()) {
            return false;
        }

        if (!b.isValid()) {
            return true;
        }

        return a.getCost() < b.getCost();
    });

    auto max_cost_trajectory = std::max_element(all_explored->begin(),
                                                all_explored->end(),
                                                [](const FullBodyTrajectory& a, const FullBodyTrajectory& b) {
        // todo: this looks fishy. It doesn't properly catch if either a or b is invalid
        if (!a.isValid() && !b.isValid()) {
            return true;
        }

        return (a.isValid() && b.isValid()) ? a.getCost() < b.getCost() : false;
    });

    min_cost = min_cost_trajectory->getCost();
    max_cost = max_cost_trajectory->getCost();
}

} // namespace visualizers

class FullBodyTrajectoryVisualizer {
public:
    explicit FullBodyTrajectoryVisualizer(
            const geometry_msgs::TransformStamped& transform_robot_frame_to_tcp_base_frame) :
            transform_robot_frame_to_tcp_base_frame_(transform_robot_frame_to_tcp_base_frame) {

    };

    visualization_msgs::MarkerArray getVisualization(const FullBodyTrajectory& full_body_trajectory,
                                                     const std_msgs::Header& header,
                                                     const std_msgs::ColorRGBA& color = visualizers::Pink()) const {
        visualization_msgs::MarkerArray body_and_camera_marker_array;
        body_and_camera_marker_array.markers.push_back(getBodyMarker(full_body_trajectory, header, color));
        body_and_camera_marker_array.markers.push_back(getCameraMarker(full_body_trajectory, header, color));

        return body_and_camera_marker_array;
    }

    visualization_msgs::MarkerArray getDeletedVisualization() const {
        visualization_msgs::MarkerArray body_and_camera_marker_array;
        body_and_camera_marker_array.markers.push_back(getDeletedBodyMarker(0));
        body_and_camera_marker_array.markers.push_back(getDeletedCameraMarker(0));

        return body_and_camera_marker_array;
    }

    visualization_msgs::MarkerArray getDeletedVisualization(const int& start_id, const int& end_id) const {
        visualization_msgs::MarkerArray all_explored_marker_array;
        addDeletedVisualization(start_id, end_id, all_explored_marker_array);

        return all_explored_marker_array;
    }

    //! special case: feed in an empty all_explored vector to have all markers up to max_id deleted
    visualization_msgs::MarkerArray getVisualization(
            const std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored,
            const std_msgs::Header& header,
            const int& max_id = -1) const {
        if (nullptr == all_explored || all_explored->empty()) {
            return getDeletedVisualization(0, max_id);
        }

        visualization_msgs::MarkerArray all_explored_marker_array;

        double min_cost;
        double max_cost;
        visualizers::getMinMaxCosts(all_explored, min_cost, max_cost);

        int id = 0;
        for (const auto &full_body_trajectory: *all_explored) {

            const std_msgs::ColorRGBA color = full_body_trajectory.isValid() ?
                                              visualizers::valueToHSV(
                                                      static_cast<float>(full_body_trajectory.getCost()),
                                                      static_cast<float>(min_cost),
                                                      static_cast<float>(max_cost)) :
                                              visualizers::LightGrey();

            auto body_marker = getBodyMarker(full_body_trajectory, header, color);
            body_marker.id = id;
            all_explored_marker_array.markers.push_back(body_marker);

            auto camera_marker = getCameraMarker(full_body_trajectory, header, color);
            camera_marker.id = id;
            all_explored_marker_array.markers.push_back(camera_marker);

            ++id;
        }

        addDeletedVisualization(id, max_id, all_explored_marker_array);

        return all_explored_marker_array;
    }

    visualization_msgs::Marker getBodyMarker(const FullBodyTrajectory& full_body_trajectory,
                                             const std_msgs::Header& header,
                                             const std_msgs::ColorRGBA& color) const {
        visualization_msgs::Marker body_trajectory_marker;
        body_trajectory_marker.header = header;
        body_trajectory_marker.ns = "body_trajectory";
        body_trajectory_marker.id = 0;
        body_trajectory_marker.action = visualization_msgs::Marker::ADD;
        body_trajectory_marker.type = visualization_msgs::Marker::LINE_STRIP;
        body_trajectory_marker.color = color;
        body_trajectory_marker.scale.x = config_.full_body_trajecotory_visualizer_line_width;
        body_trajectory_marker.pose = getZeroPose();

        const trajectory_msgs::JointTrajectory trajectory = full_body_trajectory.getJointTrajectory();
        for (const auto& trajectory_point : trajectory.points) {
            geometry_msgs::Point point;
            point.x = trajectory_point.positions[0];
            point.y = trajectory_point.positions[1];
            point.z = 0.0;

            body_trajectory_marker.points.push_back(point);
        }

        return body_trajectory_marker;
    }

    visualization_msgs::Marker getCameraMarker(const FullBodyTrajectory& full_body_trajectory,
                                               const std_msgs::Header& header,
                                               const std_msgs::ColorRGBA& color) const {
        visualization_msgs::Marker camera_orientation_marker;
        camera_orientation_marker.header = header;
        camera_orientation_marker.ns = "camera_orientation";
        camera_orientation_marker.id = 0;
        camera_orientation_marker.action = visualization_msgs::Marker::ADD;
        camera_orientation_marker.type = visualization_msgs::Marker::ARROW;
        camera_orientation_marker.color = color;
        camera_orientation_marker.scale.x = config_.full_body_trajecotory_visualizer_shaft_diameter;
        camera_orientation_marker.scale.y = config_.full_body_trajecotory_visualizer_head_diameter;
        camera_orientation_marker.scale.z = config_.full_body_trajecotory_visualizer_head_length;
        camera_orientation_marker.pose = getZeroPose();

        const trajectory_msgs::JointTrajectory trajectory = full_body_trajectory.getJointTrajectory();
        const tf2::Transform transform_final_point_local_frame_to_tcp_frame =
                getTransformationLocalFrameToTCPFrame(trajectory.points.back(),
                                                      transform_robot_frame_to_tcp_base_frame_);
        geometry_msgs::TransformStamped transform_final_point_tcp_frame_to_global_frame;
        transform_final_point_tcp_frame_to_global_frame.transform =
                tf2::toMsg(transform_final_point_local_frame_to_tcp_frame.inverse());

        geometry_msgs::Point arrow_start_point_in_tcp_frame;
        arrow_start_point_in_tcp_frame.x = 0.0;
        arrow_start_point_in_tcp_frame.y = 0.0;
        arrow_start_point_in_tcp_frame.z = 0.0;

        geometry_msgs::Point arrow_start_point_in_global_frame;
        tf2::doTransform(arrow_start_point_in_tcp_frame,
                         arrow_start_point_in_global_frame,
                         transform_final_point_tcp_frame_to_global_frame);

        camera_orientation_marker.points.push_back(arrow_start_point_in_global_frame);

        geometry_msgs::Point arrow_direction_in_tcp_frame;
        arrow_direction_in_tcp_frame.x = config_.full_body_trajecotory_visualizer_arrow_length;
        arrow_direction_in_tcp_frame.y = 0.0;
        arrow_direction_in_tcp_frame.z = 0.0;

        geometry_msgs::Point arrow_direction_in_global_frame;
        tf2::doTransform(arrow_direction_in_tcp_frame,
                         arrow_direction_in_global_frame,
                         transform_final_point_tcp_frame_to_global_frame);

        camera_orientation_marker.points.push_back(arrow_direction_in_global_frame);

        return camera_orientation_marker;
    }

    void reconfigureRequest(const FullBodyTrajectoryVisualizerConfig& config) {
        config_ = config;
    }

private:


    visualization_msgs::Marker getDeletedBodyMarker(const int& id) const {
        visualization_msgs::Marker body_trajectory_marker;
        body_trajectory_marker.ns = "body_trajectory";
        body_trajectory_marker.id = id;
        body_trajectory_marker.action = visualization_msgs::Marker::DELETE;

        return body_trajectory_marker;
    }

    visualization_msgs::Marker getDeletedCameraMarker(const int& id) const {
        visualization_msgs::Marker camera_orientation_marker;
        camera_orientation_marker.ns = "camera_orientation";
        camera_orientation_marker.id = id;
        camera_orientation_marker.action = visualization_msgs::Marker::DELETE;

        return camera_orientation_marker;
    }

    void addDeletedVisualization(const int& start_id,
                                 const int& end_id,
                                 visualization_msgs::MarkerArray& all_explored_marker_array) const {
        for (int id = start_id; id <= end_id; ++id) {
            all_explored_marker_array.markers.push_back(getDeletedBodyMarker(id));
            all_explored_marker_array.markers.push_back(getDeletedCameraMarker(id));
        }
    }

    const geometry_msgs::TransformStamped transform_robot_frame_to_tcp_base_frame_;
    FullBodyTrajectoryVisualizerConfig config_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning