#!/usr/bin/env python3

from palp_visualization.readers_writers.read_data_from_bag import \
    get_cost_from_trajectory, read_full_body_trajectory_from_bag, read_path_from_bag
from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_output_name, get_full_data_visualization_output_name
import unittest
import numpy as np
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import glob

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizePAPlannerEtnaRegression(unittest.TestCase):

    def test_visualize_pa_trajectory_planner(self):
        body_filename = get_full_data_input_name("lru_body_without_background.png")
        pan_tilt_filename = get_full_data_input_name("pan_tilt_without_background.png")
        footprint_filename = get_full_data_input_name("etna_LRU_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("etna_LRU_transform_robot_frame_to_tcp_base_frame.bag")
        path_filename = get_full_data_input_name("etna_plan.bag")

        map_filename = get_full_data_output_name("pa_trajectory_planner_etna_regression_test_aggregated_cost_map.pfm")
        poi_filename = get_full_data_output_name("pa_trajectory_planner_etna_regression_test_POI.bag")
        full_body_trajectory_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("pa_trajectory_planner_etna_regression_test_trajectories_*.bag"))])
        self.assertEqual(len(full_body_trajectory_filenames), 25)

        output_figure_filename = \
            get_full_data_visualization_output_name("pa_trajectory_planner_etna_regression_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("PATrajectoryPlanner Regression Test")
        ax = plt.gca()

        read_and_visualize_cost_map(ax, map_filename)
        read_and_plot_plan(ax, path_filename, linewidth=0.2)

        trajectory_colors = get_trajectories_colors(
            np.array([get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename))
                      for filename in full_body_trajectory_filenames]))

        for i, trajectory_filename in enumerate(full_body_trajectory_filenames):
            read_and_plot_full_body_trajectory(ax,
                                               trajectory_filename,
                                               transform_filename,
                                               frustrum_filename,
                                               color=trajectory_colors[i],
                                               linewidth_trajectory=0.1,
                                               linewidth_frustrum=0.1)

            read_and_plot_robot_footprint(ax,
                                          trajectory_filename,
                                          footprint_filename,
                                          number_of_footprints_along_trajectory=0,
                                          trajectory_topic='full_body_trajectory',
                                          linewidth=0.1,
                                          color=trajectory_colors[i],
                                          plot_initial_footprint=False)

        i_best_trajectory =\
            np.argmin([get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename))
                      for filename in full_body_trajectory_filenames])
        read_and_plot_lru_top_down_view(ax,
                                        full_body_trajectory_filenames[i_best_trajectory],
                                        body_filename,
                                        pan_tilt_filename,
                                        footprint_filename,
                                        transform_filename,
                                        number_of_plots_along_trajectory=0,
                                        plot_initial_footprint=False)

        poi = read_data_from_bag.read_topic_from_bag(poi_filename, 'poi')
        plot_goal(ax, poi.pose, linewidth=0.01, markersize=2.0, color="pink")

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization',
                    'test_visualize_pa_trajectory_planner_etna_regression',
                    TestVisualizePAPlannerEtnaRegression)
