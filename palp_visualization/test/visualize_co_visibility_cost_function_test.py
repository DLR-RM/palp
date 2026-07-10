#!/usr/bin/env python3
from palp_visualization.readers_writers.read_data_from_bag import get_cost_from_trajectory, \
    read_full_body_trajectory_from_bag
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


class TestVisualizeCoVisibilityTrajectoryCostFunction(unittest.TestCase):

    def test_visualize_co_visibility_trajectory_cost_function(self):
        map_filename = get_full_data_input_name("grid_map_without_obstacles.pfm")
        L_shaped_feature_map_filename = get_full_data_input_name("L_shaped_feature_map.bag")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")

        feature_map_filename = \
            get_full_data_output_name("co_visibility_trajectory_cost_function_test_feature_map.bag")
        prepared_feature_map_filename = \
            get_full_data_output_name("co_visibility_trajectory_cost_function_test_prepared_feature_map.bag")
        full_body_trajectory_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("co_visibility_trajectory_cost_function_test_trajectories_*.bag"))])
        self.assertEqual(len(full_body_trajectory_filenames), 5)
        co_visible_feature_map_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("co_visibility_trajectory_cost_function_test_co_visible_feature_map_*.bag"))])
        self.assertEqual(len(co_visible_feature_map_filenames), 5)

        output_figure_filename = (
            get_full_data_visualization_output_name("co_visibility_trajectory_cost_function_test.png"))

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("Co-Visibility Cost Function Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map(ax, map_filename)
        read_and_plot_feature_map(ax, feature_map_filename, offset=offset, markersize=1.0)
        read_and_plot_feature_map(ax, prepared_feature_map_filename, offset=offset, markersize=2.0)

        # all 5 trajectories have the same robot trajectory, thus we only plot one of it in black
        read_and_plot_trajectory(
            ax, full_body_trajectory_filenames[0], offset=offset, trajectory_topic='full_body_trajectory', color='black')
        read_and_plot_robot_footprint(ax,
                                      full_body_trajectory_filenames[0],
                                      footprint_filename,
                                      0,
                                      offset=offset,
                                      trajectory_topic='full_body_trajectory')
        read_and_plot_camera_frustrum_at_start_of_trajectory(ax,
                                                             full_body_trajectory_filenames[0],
                                                             transform_filename,
                                                             frustrum_filename,
                                                             offset=offset)

        trajectory_colors = get_trajectories_colors(
            np.array([get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename))
                      for filename in full_body_trajectory_filenames]))

        for i, [full_body_trajectory_filename, feature_map_filename, color] in \
                enumerate(zip(full_body_trajectory_filenames, co_visible_feature_map_filenames, trajectory_colors)):
            read_and_plot_feature_map(ax, feature_map_filename, offset=offset, color=color, markersize=0.5)

            read_and_plot_camera_frustrum_at_end_of_trajectory(ax,
                                                               full_body_trajectory_filename,
                                                               transform_filename,
                                                               frustrum_filename,
                                                               color=trajectory_colors[i],
                                                               offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization',
                    'test_visualize_co_visibility_trajectory_cost_function',
                    TestVisualizeCoVisibilityTrajectoryCostFunction)
