//
// Created by fisc_m7 on 1/3/23.
//

#pragma once

//std
#include <memory>

// trajectory_planner
#include "palp_trajectory_planning/trajectory_planner/DWAPlanner.h"
#include "palp_trajectory_planning/trajectory_planner/CoVisibilityFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectory.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectoryGenerator.h"
#include "palp_trajectory_planning/trajectory_planner/FullBodyTrajectorySearch.h"
#include "palp_trajectory_planning/trajectory_planner/LocalPlannerUtil.h"
#include "palp_trajectory_planning/trajectory_planner/PATrajectoryPlannerUtil.h"
#include "palp_trajectory_planning/trajectory_planner/PanTiltAlignmentFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/PanTiltMaxAnglesFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/PerceptionPathTrackingFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/POIFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/SuppressPanTiltMotionFullBodyTrajectoryCostFunction.h"
#include "palp_trajectory_planning/trajectory_planner/TrajectoryPlannerParametersAndConfig.h"

namespace palp_trajectory_planning {
namespace trajectory_planner {

class PATrajectoryPlanner {
public:
    PATrajectoryPlanner(std::shared_ptr<PATrajectoryPlannerUtil> pa_trajectory_planner_util,
                        std::shared_ptr<LocalPlannerUtil> dwa_planner_util);

    void reconfigureRequest(const PATrajectoryPlannerConfig &config) {
        DWAPlannerConfig dwa_planner_config;
        populateDWAPlannerConfig(config, dwa_planner_config);
        dwa_planner_.reconfigureRequest(dwa_planner_config);

        populateFullBodyTrajectoryGeneratorConfig(config, full_body_trajectory_generator_config_);

        PanTiltConfig pan_tilt_config;
        populatePanTiltConfig(config, pan_tilt_config);
        pan_tilt_max_angles_cost_->reconfigureRequest(pan_tilt_config);
        pan_tilt_alignment_cost_->reconfigureRequest(pan_tilt_config);
        perception_path_tracking_cost_->reconfigureRequest(pan_tilt_config);
        suppress_pan_tilt_motions_cost_->reconfigureRequest(pan_tilt_config);
        poi_cost_->reconfigureRequest(pan_tilt_config);
        co_visibility_cost_->reconfigureRequest(pan_tilt_config);
    }

    bool setPlanForNewGoal(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
        return (dwa_planner_.setPlanForNewGoal(orig_global_plan) &&
                perception_path_tracking_cost_->setPlan(orig_global_plan));
    }

    void updatePlanAndLocalCosts(const geometry_msgs::PoseStamped& global_pose,
                                 const std::vector<geometry_msgs::PoseStamped>& new_plan,
                                 const std::vector<geometry_msgs::Point>& footprint_spec) {
        dwa_planner_.updatePlanAndLocalCosts(global_pose, new_plan, footprint_spec);
        perception_path_tracking_cost_->setPlan(new_plan);
    }

    void setPOI(const geometry_msgs::PoseStamped& poi) { poi_cost_->prepare(poi); }

    //! returns the POI tracked by the perception path tracking cost function
    geometry_msgs::PoseStamped getPerceptionTrackedPose() const {
        return perception_path_tracking_cost_->getTrackedPOI();
    }

    //! returns the POI tracked by the perception path tracking cost function
    geometry_msgs::PointStamped getPerceptionTrackedPoint() const {
        const geometry_msgs::PoseStamped POI_as_pose = perception_path_tracking_cost_->getTrackedPOI();
        geometry_msgs::PointStamped POI_as_point;
        POI_as_point.header = POI_as_pose.header;
        POI_as_point.point = POI_as_pose.pose.position;

        return POI_as_point;
    }

    //! returns the prepared features (after call to findBestFullBodyTrajectory)
    void getPreparedFeatures(Feature3DVector& features) const {
        return co_visibility_cost_->getPreparedFeatures(features);
    }

    //! returns the prepared features (after call to findBestFullBodyTrajectory)
    void getPreparedFeatures(sensor_msgs::PointCloud2& features) const {
        return co_visibility_cost_->getPreparedFeatures(features);
    }

    /**
     * @brief For debugging, feed getPreparedFeatures to check for co-visibility.
     *
     * @param joint_trajectory_point_in_local_frame
     * @param features
     * @return
     */
    Feature3DVector checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const Feature3DVector& features) {
        return co_visibility_cost_->checkVisibility(joint_trajectory_point_in_local_frame, features);
    }

    /**
     * @brief For debugging, feed getPreparedFeatures to check for co-visibility.
     *
     * @param joint_trajectory_point_in_local_frame
     * @param features
     * @return
     */
    sensor_msgs::PointCloud2 checkVisibility(
            const trajectory_msgs::JointTrajectoryPoint& joint_trajectory_point_in_local_frame,
            const sensor_msgs::PointCloud2& features) {
        return co_visibility_cost_->checkVisibility(joint_trajectory_point_in_local_frame, features);
    }

    // used for visualization only, total_costs are not really total costs

    //! For debugging only, forwarded from local planner
    bool getCellCosts(int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost) {
        return dwa_planner_.getCellCosts(cx, cy, path_cost, goal_cost, occ_cost, total_cost);
    }

    bool findBestFullBodyTrajectory(
        const geometry_msgs::PoseStamped& global_pose,
        const geometry_msgs::PoseStamped& global_vel,
        const Eigen::Vector2f& pan_tilt_position,
        const Eigen::Vector2f& pan_tilt_velocity,
        Eigen::Vector3f& command_body_velocities,
        Eigen::Vector2f& command_pan_tilt_velocities,
        FullBodyTrajectory& best_full_body_trajectory,
        std::shared_ptr<std::vector<FullBodyTrajectory>> all_explored = nullptr);

private:
    std::shared_ptr<PATrajectoryPlannerUtil> pa_trajectory_planner_util_;
    DWAPlanner dwa_planner_;

    FullBodyTrajectoryGeneratorConfig full_body_trajectory_generator_config_;

    // don't change the order of these private members as it will break the initialization
    std::shared_ptr<PanTiltMaxAnglesFullBodyTrajectoryCostFunction> pan_tilt_max_angles_cost_;
    std::shared_ptr<PanTiltAlignmentFullBodyTrajectoryCostFunction> pan_tilt_alignment_cost_;
    std::shared_ptr<PerceptionPathTrackingFullBodyTrajectoryCostFunction> perception_path_tracking_cost_;
    std::shared_ptr<SuppressPanTiltMotionFullBodyTrajectoryCostFunction> suppress_pan_tilt_motions_cost_;
    std::shared_ptr<POIFullBodyTrajectoryCostFunction> poi_cost_;
    std::shared_ptr<CoVisibilityFullBodyTrajectoryCostFunction> co_visibility_cost_;
    std::vector<std::shared_ptr<FullBodyTrajectoryCostFunction>> full_body_trajectory_cost_functions_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning