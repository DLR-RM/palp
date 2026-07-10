//
// Created by fisc_m7 on 1/5/23.
//

#pragma once

// Eigen
#include "Eigen/Core"

// ROS
#include "geometry_msgs/PoseStamped.h"
#include "trajectory_msgs/JointTrajectory.h"

// tf2
#include "tf/transform_datatypes.h"

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/msgs_helpers.h"
#include "palp_trajectory_planning/trajectory_planner/trajectory.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

using Vector5d = Eigen::Matrix<double, 5, 1>;

namespace full_body_trajectory {
    /**
     * @brief Returns a string with the joint names
     * @return The joint names
     */
    inline std::vector<std::string> getJointNames() {
        return {{"x"},
                {"y"},
                {"theta"},
                {"pan"},
                {"tilt"}};
    }

    /**
     * @brief only kept for convenience, to allow braced initialization.
     * Once eigen 3.4+ is used upstream, this will be removed. We rather want fixed size containers for initialization.
     *
     * @param positions
     * @param velocities
     * @param accelerations
     * @param cost_motion
     * @param cost_perception
     * @param time_from_start
     * @return
     */
    inline trajectory_msgs::JointTrajectoryPoint populateJointTrajectoryPoint(const std::vector<double> &positions,
                                                                              const std::vector<double> &velocities,
                                                                              const std::vector<double> &accelerations,
                                                                              const double cost_motion,
                                                                              const double cost_perception,
                                                                              const double time_from_start) {
        trajectory_msgs::JointTrajectoryPoint trajectory_point;
        trajectory_point.positions = positions;
        trajectory_point.velocities = velocities;
        trajectory_point.accelerations = accelerations;
        trajectory_point.effort.resize(5);
        trajectory_point.effort[0] = cost_motion;
        trajectory_point.effort[1] = cost_motion;
        trajectory_point.effort[2] = cost_motion;
        trajectory_point.effort[3] = cost_perception;
        trajectory_point.effort[4] = cost_perception;
        trajectory_point.time_from_start = ros::Duration{time_from_start};

        return trajectory_point;
    }

    inline trajectory_msgs::JointTrajectoryPoint populateJointTrajectoryPoint(const Vector5d &positions,
                                                                              const Vector5d &velocities,
                                                                              const Vector5d &accelerations,
                                                                              const double cost_motion,
                                                                              const double cost_perception,
                                                                              const double time_from_start) {
        trajectory_msgs::JointTrajectoryPoint trajectory_point;

        trajectory_point.positions = {positions[0], positions[1], positions[2], positions[3], positions[4]};
        trajectory_point.velocities = {velocities[0], velocities[1], velocities[2], velocities[3], velocities[4]};
        trajectory_point.accelerations =
                {accelerations[0], accelerations[1], accelerations[2], accelerations[3], accelerations[4]};
        trajectory_point.effort.resize(5);
        trajectory_point.effort[0] = cost_motion;
        trajectory_point.effort[1] = cost_motion;
        trajectory_point.effort[2] = cost_motion;
        trajectory_point.effort[3] = cost_perception;
        trajectory_point.effort[4] = cost_perception;
        trajectory_point.time_from_start = ros::Duration{time_from_start};

        return trajectory_point;
    }

    /**
     * @brief Populates a jointTrajectoryPoint with the positions provided, all other fields as NaN
     * @param global_pose
     * @param pan_tilt_position
     * @return
     */
    inline trajectory_msgs::JointTrajectoryPoint getStaticJointTrajectoryPoint(
                                                                            const geometry_msgs::Pose& robot_pose,
                                                                            const Eigen::Vector2f& pan_tilt_position) {
        Vector5d positions;
        positions << robot_pose.position.x,
                     robot_pose.position.y,
                     tf::getYaw(robot_pose.orientation),
                     pan_tilt_position[0],
                     pan_tilt_position[1];
        Vector5d nans;
        nans << std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN();

        return populateJointTrajectoryPoint(positions, nans, nans,
                                            std::numeric_limits<double>::quiet_NaN(),
                                            std::numeric_limits<double>::quiet_NaN(),
                                            0.0);
    }

    /**
    * @brief Extract the robot pose from a joint trajectory point.
    * @param joint_trajectory_point The index of the point to get
    *
    * @return returns the pose
    */
    inline geometry_msgs::Pose getRobotPoseFromJointTrajectoryPoint(
            const trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) {
        return getGroundBasedRobotPose(
                static_cast<float>(joint_trajectory_point.positions.at(0)),
                static_cast<float>(joint_trajectory_point.positions.at(1)),
                static_cast<float>(joint_trajectory_point.positions.at(2)));
    }

    /**
     * @brief Extract the TCP pose relative to tcp base from a joint trajectory point.
     * @param joint_trajectory_point The index of the point to get
     *
     * @return returns the TCP pose
     */
    inline geometry_msgs::Pose getTCPPoseInTCPBaseFrameFromJointTrajectoryPoint(
            const trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) {
        geometry_msgs::Pose TCP_pose_in_tcp_base_frame;
        TCP_pose_in_tcp_base_frame.position.x = 0.0;
        TCP_pose_in_tcp_base_frame.position.y = 0.0;
        TCP_pose_in_tcp_base_frame.position.z = 0.0;
        TCP_pose_in_tcp_base_frame.orientation =
                tf::createQuaternionMsgFromRollPitchYaw(0.0,
                                                        joint_trajectory_point.positions.at(4),
                                                        joint_trajectory_point.positions.at(3));

        return TCP_pose_in_tcp_base_frame;
    }

    /**
     * @brief Extract the TCP pose relative to tcp base from a joint trajectory point.
     * @param joint_trajectory_point The index of the point to get
     *
     * @return returns the TCP pose
     */
    inline double getEuclideanDistance(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_0,
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_1) {

        const double delta_x = joint_trajectory_point_0.positions[0] - joint_trajectory_point_1.positions[0];
        const double delta_y = joint_trajectory_point_0.positions[1] - joint_trajectory_point_1.positions[1];

        return std::sqrt(delta_x * delta_x + delta_y * delta_y);
    }
}  // namespace full_body_trajectory

/**
* @class FullBodyTrajectory
* @brief Holds a FullBodyTrajectory generated by considering an x, y, and theta velocity
*/
    class FullBodyTrajectory {
    public:
        FullBodyTrajectory() : time_delta_(-1.0), repect_perception_cost_for_planning(true) {};

        explicit FullBodyTrajectory(const Trajectory &body_trajectory,
                                    const bool &repect_perception_cost_for_planning = true);

        ///< @brief If perception cost is used for trajectory scoring
        bool repect_perception_cost_for_planning;

        static const int dof = 5;

        void setHeader(const std_msgs::Header &header) {
            joint_trajectory_.header = header;
        }

        std_msgs::Header getHeader() const {
            return joint_trajectory_.header;
        }

        double getTimeDelta() { return time_delta_; }

        double getCost() const {
            if (joint_trajectory_.points.empty()) {
                return -1;
            }

            // the cost for motion is saved in all first three effort entries (thus using here effort.front()
            // and the cost of perception is saved in all if the last two effort entries (thus using here effort.back()
            double cost_motion = joint_trajectory_.points.front().effort.front();
            double cost_perception =
                    repect_perception_cost_for_planning ? joint_trajectory_.points.front().effort.back() : 0;

            return (cost_motion < 0 || cost_perception < 0) ? -1 : cost_motion + cost_perception;
        }

        bool setCosts(const double &cost_motion, const double &cost_perception) {
            if (joint_trajectory_.points.empty()) {
                return false;
            }

            for (auto &point: joint_trajectory_.points) {
                point.effort[0] = cost_motion;
                point.effort[1] = cost_motion;
                point.effort[2] = cost_motion;
                point.effort[3] = cost_perception;
                point.effort[4] = cost_perception;
            }

            return true;
        }

        bool setMotionCost(const double &cost_motion) {
            if (joint_trajectory_.points.empty()) {
                return false;
            }

            for (auto &point: joint_trajectory_.points) {
                point.effort[0] = cost_motion;
                point.effort[1] = cost_motion;
                point.effort[2] = cost_motion;
            }

            return true;
        }

        bool setInvalidMotionCost() {
            return setMotionCost(-1);
        }

        bool setPerceptionCost(const double &cost_perception) {
            if (joint_trajectory_.points.empty()) {
                return false;
            }

            for (auto &point: joint_trajectory_.points) {
                point.effort[3] = cost_perception;
                point.effort[4] = cost_perception;
            }

            return true;
        }

        bool setInvalidPerceptionCost() {
            return setPerceptionCost(-1);
        }

        bool addMotionCost(const double &cost_motion) {
            if (joint_trajectory_.points.empty()) {
                return false;
            }

            if (cost_motion < 0) {
                setInvalidMotionCost();
            } else {
                for (auto &point: joint_trajectory_.points) {
                    point.effort[0] += cost_motion;
                    point.effort[1] += cost_motion;
                    point.effort[2] += cost_motion;
                }
            }

            return true;
        }

        bool addPerceptionCost(const double &cost_perception) {
            if (joint_trajectory_.points.empty()) {
                return false;
            }

            if (cost_perception < 0) {
                setInvalidPerceptionCost();
            } else {
                for (auto &point: joint_trajectory_.points) {
                    point.effort[3] += cost_perception;
                    point.effort[4] += cost_perception;
                }
            }

            return true;
        }

        bool isValid() const {
            return getCost() >= 0.0;
        };

        size_t getSize() const {
            return joint_trajectory_.points.size();
        }

        /**
         * @brief  Get a point within the trajectory
         * @param index The index of the point to get
         * @param joint_trajectory_point
         *
         * @return returns true if index within range, false otherwise
         */
        bool getPoint(const size_t &index, trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) const {
            if (index >= joint_trajectory_.points.size()) {
                return false;
            }
            joint_trajectory_point = joint_trajectory_.points.at(index);

            return true;
        }

        /**
         * @brief  Set a point within the trajectory
         * @param index The index of the point to set
         * @param joint_trajectory_point
         *
         * @return returns true if index within range, false otherwise
         */
        bool setPoint(const size_t &index, const trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) {
            if (index >= joint_trajectory_.points.size()) {
                return false;
            }
            joint_trajectory_.points.at(index) = joint_trajectory_point;

            return true;
        };

        /**
         * @brief  Add a point to the end of a trajectory
         * @param joint_trajectory_point
         */
        void addPoint(const trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) {
            joint_trajectory_.points.emplace_back(joint_trajectory_point);
        }

        /**
         * @brief Gets a copy of the first point of the trajectory
         * @param joint_trajectory_point
         *
         * @return true if end point could be returned
         */
        bool getStartpoint(trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) const {
            if (joint_trajectory_.points.empty()) {
                return false;
            }
            joint_trajectory_point = joint_trajectory_.points.front();

            return true;
        };

        /**
         * @brief Gets a copy of the last point of the trajectory
         * @param joint_trajectory_point
         *
         * @return true if end point could be returned
         */
        bool getEndpoint(trajectory_msgs::JointTrajectoryPoint &joint_trajectory_point) const {
            if (joint_trajectory_.points.empty()) {
                return false;
            }
            joint_trajectory_point = joint_trajectory_.points.back();

            return true;
        };

        /**
         * @brief Get a pose within the trajectory
         * @param index The index of the point to get
         * @param robot_pose
         *
         * @return returns true if index within range, false otherwise
         */
        bool getRobotPose(const size_t &index, geometry_msgs::PoseStamped& robot_pose) {
            trajectory_msgs::JointTrajectoryPoint joint_trajectory_point;
            if (!getPoint(index, joint_trajectory_point)) {
                return false;
            }

            robot_pose.pose = full_body_trajectory::getRobotPoseFromJointTrajectoryPoint(joint_trajectory_point);
            robot_pose.header = getHeader();

            return true;
        }

        //! see @ref getRobotPoseInGlobalFrame
        bool getRobotPoseAtEndOfTrajectory(geometry_msgs::PoseStamped& robot_pose) {
            return getRobotPose(joint_trajectory_.points.size() - 1, robot_pose);
        }

        //! see @ref getRobotPoseInGlobalFrame
        bool getRobotPoseAtStartOfTrajectory(geometry_msgs::PoseStamped& robot_pose) {
            return getRobotPose(0, robot_pose);
        }

        /**
         * @brief  Return the number of points in the trajectory
         * @return The number of points in the trajectory
         */
        size_t getPointsSize() const { return joint_trajectory_.points.size(); };

        /**
         * @brief Return the trajectory as JointTrajectory
         *
         * Header field will be uninitialized
         *
         * @return Trajectory as trajectory_msgs/JointTrajectory.msg
         */
        trajectory_msgs::JointTrajectory getJointTrajectory() const {
            return joint_trajectory_;
        };

    private:
        trajectory_msgs::JointTrajectory joint_trajectory_;

        ///< @brief The time gap between points
        double time_delta_;
    };

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
