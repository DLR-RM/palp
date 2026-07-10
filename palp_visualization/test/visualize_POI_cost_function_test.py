#!/usr/bin/env python3
from palp_visualization.readers_writers.read_data_from_yaml import \
    read_trajectories_costs_as_numpy_array_from_yaml
from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_output_name, get_full_data_visualization_output_name
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('Cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizePOICostFunction(unittest.TestCase):

    def test_visualize_poi_cost_function(self):
        map_filename = get_full_data_input_name("grid_map_without_obstacles.pfm")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")
        poi_filename = get_full_data_input_name("poi_for_cost_function_test.bag")
        full_body_trajectory_filenames = \
            [get_full_data_input_name("5_viewing_directions_full_body_trajectories_{}.bag".format(i)) for i in
             range(0, 5)]

        trajectories_costs_filenames = \
            get_full_data_output_name("poi_cost_function_test_trajectories_costs.yaml")

        output_figure_filename = get_full_data_visualization_output_name("poi_cost_function_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("POI Cost Function Test")
        ax = plt.gca()

        offset = [100, 100]

        # all 5 trajectories have the same robot trajectory, thus we only plot one of it in black
        read_and_visualize_cost_map_and_plot_trajectory(
            ax, map_filename, full_body_trajectory_filenames[0], offset=offset, trajectory_topic='full_body_trajectory')
        read_and_plot_robot_footprint(ax,
                                      full_body_trajectory_filenames[0],
                                      footprint_filename,
                                      number_of_footprints_along_trajectory=0,
                                      offset=offset,
                                      trajectory_topic='full_body_trajectory')

        poi = read_data_from_bag.read_topic_from_bag(poi_filename, 'poi')
        plot_goal(ax, poi.pose, offset=offset)

        trajectory_colors = get_trajectories_colors(
            read_trajectories_costs_as_numpy_array_from_yaml(trajectories_costs_filenames))

        for i, trajectory_filename in enumerate(full_body_trajectory_filenames):
            read_and_plot_camera_frustrum_at_end_of_trajectory(ax,
                                                               trajectory_filename,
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
    rosunit.unitrun('palp_visualization', 'test_visualize_poi_cost_function', TestVisualizePOICostFunction)
