//
// Created by fisc_m7 on 1/5/24.
//

// std
#include <mutex>

// ROS
#include "actionlib/server/simple_action_server.h"
#include "ros/ros.h"

// TF2
#include "tf2_ros/transform_listener.h"

// rmc_control_msgs
#include "rmc_control_msgs/follow_pathAction.h"

// costmap_2d
#include "palp_trajectory_planning/costmap_2d/ros/Costmap2DROS.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"
#include "palp_trajectory_planning/trajectory_planner/ros/FeatureMap3DROS.h"
#include "palp_trajectory_planning/trajectory_planner/ros/PathSubscriber.h"
#include "palp_trajectory_planning/trajectory_planner/ros/PATrajectoryPlannerROS.h"

using namespace palp_trajectory_planning::costmap_2d;
using namespace palp_trajectory_planning::trajectory_planner;

class PATrajectoryPlannerActionServer {
public:
    PATrajectoryPlannerActionServer(ros::NodeHandle node_handle,
                                    const std::string& name,
                                    std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                    std::shared_ptr<FeatureMap3DROS> feature_map_3d_ros) :
            action_server_(node_handle,
                       name,
                       boost::bind(&PATrajectoryPlannerActionServer::followPathActionCallback, this),
                       false),
            node_handle_(node_handle),
            path_subscriber_(node_handle),
            body_velocity_command_publisher_(node_handle.advertise<geometry_msgs::Twist>("cmd_vel", 1)),
            pan_tilt_velocity_command_publisher_(
                    node_handle.advertise<rmc_control_msgs::PantiltCmd>("pan_tilt_cmd", 1)),
            costmap_2d_ros_(std::make_shared<Costmap2DROS>(node_handle, tf_buffer)),
            feature_map_3d_ros_(feature_map_3d_ros),
            pa_trajectory_planner_ros_(node_handle, tf_buffer, costmap_2d_ros_, feature_map_3d_ros_)
    {
        action_server_.start();
    }

    void followPathActionCallback() {
        while (!costmap_2d_ros_->isDataAvailable()) {
            ROS_INFO_STREAM("Waiting for CostMap data to be available.");
            sleep(1.0);
        }
        pa_trajectory_planner_ros_.setCostMap(costmap_2d_ros_->getCostmap());

        while (!feature_map_3d_ros_->isDataAvailable()) {
            ROS_INFO_STREAM("Waiting for FeatureMap data to be available.");
            sleep(1.0);
        }

        while (!path_subscriber_.isDataAvailable()) {
            ROS_INFO_STREAM("Waiting for path data to be available.");
            sleep(1.0);
        }
        pa_trajectory_planner_ros_.setPlanForNewGoal(path_subscriber_.getPath());

        auto parameters = PATrajectoryPlannerROSParameters{ros::NodeHandle{"~"}};
        parameters.fromParamServer();
        ros::Rate trajectory_planning_rate(parameters.trajectory_generation_frequency);
        while (node_handle_.ok()) {
            if (action_server_.isPreemptRequested()) {
                ROS_INFO_STREAM("Preempted action!");
                action_server_.setPreempted();
                body_velocity_command_publisher_.publish(getZeroTwist());
                pa_trajectory_planner_ros_.publishDeletedMarkers();

                double current_distance_to_goal;
                pa_trajectory_planner_ros_.isGoalReached(current_distance_to_goal);

                rmc_control_msgs::follow_pathResult result;
                result.success = false;
                result.final_distance_to_goal = static_cast<float>(current_distance_to_goal);
                action_server_.setSucceeded(result);

                return;
            }

            double current_distance_to_goal;
            bool is_goal_reached = pa_trajectory_planner_ros_.isGoalReached(current_distance_to_goal);
            if (is_goal_reached) {
                ROS_INFO_STREAM("Goal reached!");
                body_velocity_command_publisher_.publish(getZeroTwist());
                pa_trajectory_planner_ros_.publishDeletedMarkers();
                
                rmc_control_msgs::follow_pathResult result;
                result.success = true;
                result.final_distance_to_goal = static_cast<float>(current_distance_to_goal);
                action_server_.setSucceeded(result);
                return;

            } else if (current_distance_to_goal >= 0.0) {
                rmc_control_msgs::follow_pathFeedback feedback;
                feedback.current_distance_to_goal = static_cast<float>(current_distance_to_goal);
                action_server_.publishFeedback(feedback);
            }

            if (costmap_2d_ros_->isNewDataAvailable(pa_trajectory_planner_ros_.getLastCostMapUpdate())) {
                pa_trajectory_planner_ros_.setCostMap(costmap_2d_ros_->getCostmap());
            }
            if (path_subscriber_.isNewDataAvailable(pa_trajectory_planner_ros_.getLastPathUpdate())) {
                pa_trajectory_planner_ros_.updatePlanForCurrentGoal(path_subscriber_.getPath());
            }

            geometry_msgs::Twist body_velocity;
            rmc_control_msgs::PantiltCmd pan_tilt_velocities;
            if (pa_trajectory_planner_ros_.computeVelocityCommands(body_velocity, pan_tilt_velocities)){
                body_velocity_command_publisher_.publish(body_velocity);
                pan_tilt_velocity_command_publisher_.publish(pan_tilt_velocities);
            } else {
                ROS_ERROR_STREAM("Could not compute velocity command!");
                body_velocity_command_publisher_.publish(getZeroTwist());
                pan_tilt_velocity_command_publisher_.publish(getZeroPanTiltVelocityCommand());
            }

            ROS_DEBUG_STREAM("Current trajectory planning cycle duration: " <<
                             trajectory_planning_rate.cycleTime() << ".");
            if (parameters.use_trajectory_generation_frequency) {
                trajectory_planning_rate.sleep();
            } else {
                trajectory_planning_rate.reset();
            }
        }
    }

private:
    actionlib::SimpleActionServer<rmc_control_msgs::follow_pathAction> action_server_;
    ros::Publisher body_velocity_command_publisher_;
    ros::Publisher pan_tilt_velocity_command_publisher_;

    // don't change the order of these private members as it will break the initialization
    std::shared_ptr<Costmap2DROS> costmap_2d_ros_;
    std::shared_ptr<FeatureMap3DROS> feature_map_3d_ros_;
    PATrajectoryPlannerROS pa_trajectory_planner_ros_;

    PathSubscriber path_subscriber_;

    ros::NodeHandle node_handle_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pa_trajectory_planner");
    ros::NodeHandle node_handle;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer = std::make_shared<tf2_ros::Buffer>(ros::Duration(10));
    tf2_ros::TransformListener tf_listener(*tf_buffer);
    // waiting for the buffer to fill ...
    ros::Rate(1.0).sleep();

    // The number of threads in the spinner is a wild guess. Reasoning is, we don't want to block/deadlock the
    // action server/feature map by handling their callbacks.
    ros::AsyncSpinner spinner(4);
    spinner.start();

    std::shared_ptr<FeatureMap3DROS> feature_map_3d_ros = std::make_shared<FeatureMap3DROS>(node_handle, tf_buffer);

    // We first start the spinner, since during construction of the PATrajectoryPlannerROS we check for
    // availability of cost_map, we first need to receive the data.
    PATrajectoryPlannerActionServer trajectory_planner_action_server {node_handle,
                                                                      "pa_trajectory_planner",
                                                                      tf_buffer,
                                                                      feature_map_3d_ros};

    ros::Rate sleep_rate(1.0);
    while(ros::ok()) {
        //todo add runtime statistics
        feature_map_3d_ros->setCurrentPosition();
        feature_map_3d_ros->publishFeatureMap3D();
        feature_map_3d_ros->publishPreparedFeatureMap3D();
        sleep_rate.sleep();
    }

    return 0;
}
