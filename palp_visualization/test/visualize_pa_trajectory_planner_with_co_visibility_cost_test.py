#!/usr/bin/env python3

from palp_visualization.readers_writers.read_data_from_bag import \
    get_cost_from_trajectory, read_full_body_trajectory_from_bag, read_path_from_bag, get_best_cost_index
from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_output_name, get_full_data_visualization_output_name, glob_filenames
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import glob
import os

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('Cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizePAPlannerWithCoVisibilityCost(unittest.TestCase):

    def test_visualize_pa_trajectory_planner_with_co_visibility_cost(self):
        map_filename = get_full_data_input_name("grid_map_with_circular_obstacle_in_first_quadrant.pfm")
        L_shaped_feature_map_filename = get_full_data_input_name("L_shaped_feature_map.bag")
        path_filename = get_full_data_input_name("8_directions_path_1.bag")
        body_filename = get_full_data_input_name("lru_body_without_background.png")
        pan_tilt_filename = get_full_data_input_name("pan_tilt_without_background.png")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")

        prepared_feature_map_filename = \
            get_full_data_output_name("pa_trajectory_planner_with_co_visibility_cost_test_prepared_feature_map.bag")
        full_body_trajectory_filenames = glob_filenames(
            get_full_data_output_name("pa_trajectory_planner_with_co_visibility_cost_test_trajectories_*.bag"))
        self.assertEqual(len(full_body_trajectory_filenames), 17)

        output_figure_filename = \
            get_full_data_visualization_output_name("pa_trajectory_planner_with_co_visibility_cost_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("PATrajectoryPlanner with Co-Visibility Cost Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map(ax, map_filename)
        # visualize_array_as_map(ax, getWhiteCostMap(read_write_pfm.read_pfm(map_filename)[0])) # use this for white map
        read_and_plot_feature_map(ax, L_shaped_feature_map_filename, offset=offset)
        read_and_plot_feature_map(ax, prepared_feature_map_filename, offset=offset, markersize=0.5)

        read_and_plot_camera_frustrum_at_start_of_trajectory(ax,
                                                             full_body_trajectory_filenames[0],
                                                             transform_filename,
                                                             frustrum_filename,
                                                             offset=offset)

        trajectory_costs = np.array([get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename))
                                     for filename in full_body_trajectory_filenames])
        i_best_trajectory = get_best_cost_index(trajectory_costs)

        trajectory_colors = get_trajectories_colors(trajectory_costs)
        valid_idx = np.where(trajectory_costs >= 0.0)[0]
        min_index = valid_idx[trajectory_costs[valid_idx].argmin()]
        min_cost_trajectory_color = trajectory_colors[min_index]
        min_cost_feature_map_filename = \
            get_full_data_output_name(
                "pa_trajectory_planner_with_co_visibility_cost_test_co_visible_feature_map_{}.bag".format(min_index))
        self.assertTrue(os.path.exists(min_cost_feature_map_filename))

        for i, trajectory_filename in enumerate(full_body_trajectory_filenames):
            if i == i_best_trajectory:
                continue

            read_and_plot_full_body_trajectory(ax,
                                               trajectory_filename,
                                               transform_filename,
                                               frustrum_filename,
                                               color=trajectory_colors[i],
                                               offset=offset)
            read_and_plot_robot_footprint(ax,
                                          trajectory_filename,
                                          footprint_filename,
                                          number_of_footprints_along_trajectory=0,
                                          plot_initial_footprint=False,
                                          offset=offset,
                                          trajectory_topic='full_body_trajectory')

        read_and_plot_full_body_trajectory(ax,
                                           full_body_trajectory_filenames[i_best_trajectory],
                                           transform_filename,
                                           frustrum_filename,
                                           color=get_hsv_turquoise_to_pink_colormap()(0),
                                           linewidth_trajectory=2.0,
                                           linewidth_frustrum=2.0,
                                           offset=offset)

        read_and_plot_lru_top_down_view(ax,
                                        full_body_trajectory_filenames[i_best_trajectory],
                                        body_filename,
                                        pan_tilt_filename,
                                        footprint_filename,
                                        transform_filename,
                                        number_of_plots_along_trajectory=0,
                                        plot_initial_footprint=True,
                                        offset=offset)

        read_and_plot_feature_map(
            ax, min_cost_feature_map_filename, offset=offset, color=min_cost_trajectory_color, markersize=1.5)

        path = read_path_from_bag(path_filename)
        plot_plan(ax, path, offset=offset)
        goal = path.poses[-1].pose
        plot_goal(ax, goal, offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization',
                    'test_visualize_pa_trajectory_planner_with_co_visibility_cost',
                    TestVisualizePAPlannerWithCoVisibilityCost)
