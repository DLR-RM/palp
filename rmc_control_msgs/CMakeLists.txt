cmake_minimum_required(VERSION 3.0.2)
project(rmc_control_msgs)

find_package(catkin REQUIRED
             COMPONENTS actionlib_msgs
                        geometry_msgs
                        message_generation
                        std_msgs
                        trajectory_msgs)

add_message_files(DIRECTORY msg
                  FILES JointTrajectories.msg
                        PantiltCmd.msg)

add_action_files(DIRECTORY action
                 FILES follow_path.action)

generate_messages(DEPENDENCIES actionlib_msgs
                               geometry_msgs
                               std_msgs
                               trajectory_msgs)

catkin_package(CATKIN_DEPENDS actionlib_msgs
                              geometry_msgs
                              message_runtime
                              std_msgs
                              trajectory_msgs)
