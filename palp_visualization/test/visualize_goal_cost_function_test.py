#!/usr/bin/env python3

from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_visualization_output_name
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('Cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizeGoalCostFunction(unittest.TestCase):

    def test_visualize_goal_cost_function(self):
        map_filename = get_full_data_input_name("grid_map_without_obstacles.pfm")
        path_filename = get_full_data_input_name("8_directions_path_0.bag")
        trajectory_filename = get_full_data_input_name("8_directions_trajectories_0.bag")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")

        output_figure_filename = get_full_data_visualization_output_name("goal_cost_function_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("Goal Cost Function Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map_and_plot_trajectory(ax, map_filename, trajectory_filename, offset=offset)
        read_and_plot_robot_footprint(ax,
                                      trajectory_filename,
                                      footprint_filename,
                                      number_of_footprints_along_trajectory=0,
                                      offset=offset)
        path = read_data_from_bag.read_path_from_bag(path_filename)
        goal = path.poses[-1].pose
        plot_goal(ax, goal, offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization', 'test_visualize_goal_cost_function', TestVisualizeGoalCostFunction)
