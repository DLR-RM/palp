#!/usr/bin/env python3

from palp_visualization.readers_writers.read_data_from_bag import read_path_from_bag, get_cost_from_trajectory, \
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


class TestVisualizeDWAPlanner(unittest.TestCase):

    def test_visualize_dwa_planner(self):
        map_filename = get_full_data_input_name("grid_map_with_circular_obstacle_in_first_quadrant.pfm")
        path_filename = get_full_data_input_name("8_directions_path_0.bag")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")

        trajectory_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("dwa_planner_test_trajectories_*.bag"))])
        self.assertEqual(len(trajectory_filenames), 5)

        output_figure_filename = get_full_data_visualization_output_name("dwa_planner_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("DWAPlanner Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map(ax, map_filename)

        path = read_path_from_bag(path_filename)
        read_and_plot_plan(ax, path_filename, offset=offset)
        goal = path.poses[-1].pose
        plot_goal(ax, goal, offset=offset)

        trajectory_colors = get_trajectories_colors(
            np.array([get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename, topic="trajectory"))
                      for filename in trajectory_filenames]))

        for i, trajectory_filename in enumerate(trajectory_filenames):
            read_and_plot_trajectory(ax, trajectory_filename, color=trajectory_colors[i], offset=offset)
            read_and_plot_robot_footprint(ax,
                                          trajectory_filename,
                                          footprint_filename,
                                          color=trajectory_colors[i],
                                          offset=offset,
                                          number_of_footprints_along_trajectory=0)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization', 'test_visualize_dwa_planner', TestVisualizeDWAPlanner)
