#!/usr/bin/env python3

from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_output_name, get_full_data_visualization_output_name
from palp_visualization.readers_writers.read_data_from_bag import \
    get_cost_from_trajectory, read_full_body_trajectory_from_bag
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import glob

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('Cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizeFullBodyTrajectorySearch(unittest.TestCase):

    def test_visualize_full_body_trajectory_search(self):
        map_filename = get_full_data_input_name("grid_map_without_obstacles.pfm")
        poi_filename = get_full_data_input_name("poi_for_cost_function_test.bag")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")

        full_body_trajectory_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("full_body_trajectory_search_test_trajectories_*.bag"))])
        self.assertEqual(len(full_body_trajectory_filenames), 10)

        output_figure_filename = get_full_data_visualization_output_name("full_body_trajectory_search_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("Full Body Trajectory Search Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map(ax, map_filename)

        trajectory_colors = get_trajectories_colors(
            np.array([get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename))
                      for filename in full_body_trajectory_filenames]))

        for i, trajectory_filename in enumerate(full_body_trajectory_filenames):
            read_and_plot_full_body_trajectory(ax,
                                               trajectory_filename,
                                               transform_filename,
                                               frustrum_filename,
                                               color=trajectory_colors[i],
                                               offset=offset)
            read_and_plot_robot_footprint(ax,
                                          full_body_trajectory_filenames[0],
                                          footprint_filename,
                                          number_of_footprints_along_trajectory=0,
                                          offset=offset,
                                          trajectory_topic='full_body_trajectory')

        poi = read_data_from_bag.read_topic_from_bag(poi_filename, 'poi')
        plot_goal(ax, poi.pose, offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization',
                    'test_visualize_full_body_trajectory_search',
                    TestVisualizeFullBodyTrajectorySearch)
