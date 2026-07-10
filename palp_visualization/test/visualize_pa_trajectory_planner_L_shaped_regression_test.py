#!/usr/bin/env python3

from palp_visualization.readers_writers.read_data_from_bag import \
    get_cost_from_trajectory, read_full_body_trajectory_from_bag, read_path_from_bag, \
    read_pa_trajectory_planner_L_shaped_regression
from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_output_name, get_full_data_visualization_output_name
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import glob

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('Cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizePAPlannerLShapedRegression(unittest.TestCase):

    def test_visualize_pa_trajectory_planner_L_shaped_regression(self):
        test_name = "pa_trajectory_planner_L_shaped_regression_test"
        result_bag_filename = test_name + ".bag"
        test_data = read_pa_trajectory_planner_L_shaped_regression(result_bag_filename)

        cost_map = test_data["cost_map"]
        L_shaped_feature_map = test_data["feature_map"]

        body_footprint_in_robot_frame = test_data["body_footprint_in_robot_frame"]
        body_top_down_view = test_data["body_top_down_view"]
        pan_tilt_footprint_in_robot_frame = test_data["pan_tilt_footprint_in_robot_frame"]
        pan_tilt_top_down_view = test_data["pan_tilt_top_down_view"]
        transform_robot_frame_to_tcp_base_frame = test_data["transform_robot_frame_to_tcp_base_frame"]
        camera_frustrum = test_data["camera_frustrum"]

        path = test_data["path"]
        prepared_feature_maps = test_data["prepared_feature_maps"]
        # all_explored = test_data["all_explored"]
        full_body_trajectories = test_data["full_body_trajectories"]
        co_visible_feature_maps = test_data["co_visible_feature_maps"]

        trajectory_costs = np.array([get_cost_from_trajectory(trajectory) for trajectory in full_body_trajectories])
        trajectory_colors = get_trajectories_colors(trajectory_costs)

        output_figure_filename = \
            get_full_data_visualization_output_name(test_name + ".png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("PATrajectoryPlanner L-Shaped Regression Test")
        ax = plt.gca()

        offset = [100, 100]

        visualize_cost_map(ax, cost_map)
        # visualize_array_as_map(ax, getWhiteCostMap(read_write_pfm.read_pfm(map_filename)[0])) # use this for white map
        plot_feature_map(ax, L_shaped_feature_map, offset=offset)

        plot_plan(ax, path, offset=offset)
        plot_goal(ax, path.poses[-1].pose, offset=offset)

        number_of_footprints_along_trajectory = 3
        # we always plot the start and goal footprint and additionally a given number of footprints along the trajectory
        idx = np.round(np.linspace(0, len(full_body_trajectories) - 1,
                                   number_of_footprints_along_trajectory + 2)).astype(int)

        for i, (full_body_trajectory, co_visible_feature_map, color) in \
                enumerate(zip(full_body_trajectories,
                              co_visible_feature_maps,
                              trajectory_colors)):

            plot_trajectory(ax,
                            full_body_trajectory,
                            color=color,
                            offset=offset)

            plot_feature_map(
                ax, co_visible_feature_map, offset=offset, color=color, markersize=1.5)

            if i in idx:
                body_trajectory, pan_tilt_angles = \
                    read_data_from_bag.get_path_and_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory)

                plot_lru_top_down_view(ax,
                                       body_trajectory,
                                       pan_tilt_angles,
                                       transform_robot_frame_to_tcp_base_frame,
                                       body_top_down_view,
                                       body_footprint_in_robot_frame,
                                       pan_tilt_top_down_view,
                                       pan_tilt_footprint_in_robot_frame,
                                       plot_initial_footprint=False,
                                       plot_initial_footprint_only=(i == 0),
                                       offset=offset)

                if i == 0:
                    plot_camera_frustrum_at_start_of_trajectory(ax,
                                                                full_body_trajectory,
                                                                transform_robot_frame_to_tcp_base_frame,
                                                                camera_frustrum,
                                                                offset=offset)

                    plot_feature_map(
                        ax, prepared_feature_maps[i], offset=offset, color=color, markersize=1.5)

                else:
                    plot_camera_frustrum_at_end_of_trajectory(ax,
                                                              body_trajectory,
                                                              pan_tilt_angles,
                                                              transform_robot_frame_to_tcp_base_frame,
                                                              camera_frustrum,
                                                              color=color,
                                                              offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([150, 50])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()

        plot_submaps = False
        if plot_submaps:
            for i, (prepared_feature_map, full_body_trajectory, co_visible_feature_map, color) in \
                    enumerate(zip(prepared_feature_maps,
                                  full_body_trajectories,
                                  co_visible_feature_maps,
                                  trajectory_colors)):

                output_figure_filename = \
                    get_full_data_visualization_output_name(test_name + "_{}_".format(i) + ".png")

                fig = plt.figure()
                plt.clf()
                # fig.canvas.set_window_title("PATrajectoryPlanner L-Shaped Regression Test")
                ax = plt.gca()

                offset = [100, 100]

                visualize_cost_map(ax, cost_map)
                # visualize_array_as_map(ax, getWhiteCostMap(read_write_pfm.read_pfm(map_filename)[0])) # use this for white map
                # plot_feature_map(ax, L_shaped_feature_map, offset=offset)

                plot_plan(ax, path, offset=offset)
                plot_goal(ax, path.poses[-1].pose, offset=offset)

                plot_feature_map(ax, prepared_feature_map, offset=offset, markersize=0.5)
                plot_camera_frustrum_at_start_of_trajectory(ax,
                                                            full_body_trajectory,
                                                            transform_robot_frame_to_tcp_base_frame,
                                                            camera_frustrum,
                                                            offset=offset)

                plot_full_body_trajectory(ax,
                                          full_body_trajectory,
                                          transform_robot_frame_to_tcp_base_frame,
                                          camera_frustrum,
                                          color=color,
                                          offset=offset)
                # plot_robot_footprint(ax,
                #                      trajectory,
                #                      footprint_in_robot_frame,
                #                      number_of_footprints_along_trajectory=0,
                #                      offset=offset)

                plot_feature_map(
                    ax, co_visible_feature_map, offset=offset, color=color, markersize=1.5)

                plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
                # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization',
                    'test_visualize_pa_trajectory_planner_L_shaped_regression',
                    TestVisualizePAPlannerLShapedRegression)
