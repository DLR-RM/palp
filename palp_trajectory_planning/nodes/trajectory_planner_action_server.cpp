//
// Created by fisc_m7 on 6/28/23.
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
#include "palp_trajectory_planning/trajectory_planner/ros/DWAPlannerROS.h"
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"
#include "palp_trajectory_planning/trajectory_planner/ros/PathSubscriber.h"

using namespace palp_trajectory_planning::costmap_2d;
using namespace palp_trajectory_planning::trajectory_planner;

class TrajectoryPlannerActionServer {
public:
    TrajectoryPlannerActionServer(ros::NodeHandle node_handle,
                                  std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                  const std::string& name) :
        action_server_(node_handle,
                       name,
                       boost::bind(&TrajectoryPlannerActionServer::followPathActionCallback, this),
                       false),
        velocity_command_publisher_(node_handle.advertise<geometry_msgs::Twist>("cmd_vel", 1)),
        dwa_planner_ros_(),
        path_subscriber_(node_handle),
        node_handle_(node_handle)
    {
        costmap_2d_ros_ = std::make_shared<Costmap2DROS>(node_handle, tf_buffer);

        while (!costmap_2d_ros_->isDataAvailable()){
            ROS_INFO_STREAM("Waiting for CostMap data to be available.");
            sleep(1.0);
        }

        dwa_planner_ros_.initialize(node_handle, tf_buffer, costmap_2d_ros_);

        action_server_.start();
    }

    void followPathActionCallback() {
        dwa_planner_ros_.setCostMap(costmap_2d_ros_->getCostmap());

        while (!path_subscriber_.isDataAvailable()){
            ROS_INFO_STREAM("Waiting for path data to be available.");
            sleep(1.0);
        }
        dwa_planner_ros_.setPlanForNewGoal(path_subscriber_.getPath());

        auto parameters = DWAPlannerROSParameters{ros::NodeHandle{"~"}};
        parameters.fromParamServer();
        ros::Rate trajectory_planning_rate(parameters.trajectory_generation_frequency);
        while (node_handle_.ok()) {
            if (action_server_.isPreemptRequested()) {
                ROS_INFO_STREAM("Preempted action!");
                action_server_.setPreempted();

                double current_distance_to_goal;
                dwa_planner_ros_.isGoalReached(current_distance_to_goal);

                rmc_control_msgs::follow_pathResult result;
                result.success = false;
                result.final_distance_to_goal = static_cast<float>(current_distance_to_goal);
                action_server_.setSucceeded(result);

                return;
            }

            double current_distance_to_goal;
            bool is_goal_reached = dwa_planner_ros_.isGoalReached(current_distance_to_goal);
            if (is_goal_reached) {
                ROS_INFO_STREAM("Goal reached!");
                velocity_command_publisher_.publish(getZeroTwist());
                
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

            if (costmap_2d_ros_->isNewDataAvailable(dwa_planner_ros_.getLastCostMapUpdate())) {
                dwa_planner_ros_.setCostMap(costmap_2d_ros_->getCostmap());
            }

            if (path_subscriber_.isNewDataAvailable(dwa_planner_ros_.getLastPathUpdate())) {
                dwa_planner_ros_.updatePlanForCurrentGoal(path_subscriber_.getPath());
            }

            geometry_msgs::Twist velocity_command;
            if (dwa_planner_ros_.computeVelocityCommands(velocity_command)){
                velocity_command_publisher_.publish(velocity_command);
            } else {
                ROS_ERROR_STREAM("Could not compute velocity command!");
                velocity_command_publisher_.publish(getZeroTwist());
            }

            ROS_DEBUG_STREAM("Current trajectory planning cycle duration: " << trajectory_planning_rate.cycleTime() << ".");
            trajectory_planning_rate.sleep();
        }
    }

private:
    actionlib::SimpleActionServer<rmc_control_msgs::follow_pathAction> action_server_;
    ros::Publisher velocity_command_publisher_;

    DWAPlannerROS dwa_planner_ros_;
    std::shared_ptr<Costmap2DROS> costmap_2d_ros_;
    PathSubscriber path_subscriber_;

    ros::NodeHandle node_handle_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "trajectory_planner");
    ros::NodeHandle node_handle;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer = std::make_shared<tf2_ros::Buffer>(ros::Duration(10));
    tf2_ros::TransformListener tf_listener(*tf_buffer);
    // waiting for the buffer to fill ...
    ros::Rate(1.0).sleep();

    // The number of threads in the spinner is a wild guess. Reasoning is, we don't want to block the action server
    // thread by handling callback.
    ros::AsyncSpinner spinner(2);
    spinner.start();

    // We first start the spinner, since during construction of the DWAPlannerROS we check for
    // availability of cost_map, we first need to receive the data.
    TrajectoryPlannerActionServer trajectory_planner_action_server {node_handle, tf_buffer, "trajectory_planner"};

    ros::Rate sleep_rate(1.0);
    while(ros::ok()) {
        //todo add runtime statistics
        sleep_rate.sleep();
    }

    return 0;
}
