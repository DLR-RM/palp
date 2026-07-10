#!/usr/bin/env python3

from palp_visualization.readers_writers.read_data_from_bag import \
    get_cost_from_trajectory, read_full_body_trajectory_from_bag, get_best_cost_index, is_trajectory_valid, \
    read_path_from_bag
from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_output_name, get_full_data_visualization_output_name
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import glob

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizePAPlanner(unittest.TestCase):

    def test_visualize_pa_trajectory_planner(self):
        map_filename = get_full_data_input_name("grid_map_with_circular_obstacle_in_first_quadrant.pfm")
        path_filename = get_full_data_input_name("8_directions_path_0.bag")
        body_filename = get_full_data_input_name("lru_body_without_background.png")
        pan_tilt_filename = get_full_data_input_name("pan_tilt_without_background.png")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")
        poi_filename = get_full_data_input_name("poi_for_cost_function_test.bag")

        full_body_trajectory_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("pa_trajectory_planner_test_trajectories_*.bag"))])
        self.assertEqual(len(full_body_trajectory_filenames), 17)

        output_figure_filename = get_full_data_visualization_output_name("pa_trajectory_planner_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("PATrajectoryPlanner Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map(ax, map_filename)

        path = read_path_from_bag(path_filename)
        read_and_plot_plan(ax, path_filename, offset=offset)
        goal = path.poses[-1].pose
        plot_goal(ax, goal, offset=offset)

        poi = read_data_from_bag.read_topic_from_bag(poi_filename, 'poi')
        plot_goal(ax, poi.pose, offset=offset, color="black")

        costs = [get_cost_from_trajectory(read_full_body_trajectory_from_bag(filename))
                 for filename in full_body_trajectory_filenames]
        i_best_trajectory = get_best_cost_index(costs)

        # set this to 0.5 for nicer plots (less cluttered)
        footprint_scale = 1.0
        for i, trajectory_filename in enumerate(full_body_trajectory_filenames):
            if i == i_best_trajectory:
                continue

            # we skip plotting these trajectories since they clutter the plot
            set_skip_plot = {4, 6, 9, 10, 11, 12}
            if i in set_skip_plot:
                continue

            if is_trajectory_valid(costs[i]):
                read_and_plot_full_body_trajectory(ax,
                                                   trajectory_filename,
                                                   transform_filename,
                                                   frustrum_filename,
                                                   color="black",
                                                   linewidth_trajectory=0.25,
                                                   linewidth_frustrum=0.25,
                                                   offset=offset,
                                                   footprint_scale=footprint_scale)
            else:
                read_and_plot_trajectory(ax,
                                         trajectory_filename,
                                         "full_body_trajectory",
                                         color="grey",
                                         linewidth=0.5,
                                         linestyle="--",
                                         offset=offset)

        read_and_plot_full_body_trajectory(ax,
                                           full_body_trajectory_filenames[i_best_trajectory],
                                           transform_filename,
                                           frustrum_filename,
                                           color=get_hsv_turquoise_to_pink_colormap()(0),
                                           linewidth_trajectory=2.0,
                                           linewidth_frustrum=2.0,
                                           offset=offset,
                                           footprint_scale=footprint_scale)

        read_and_plot_lru_top_down_view(ax,
                                        full_body_trajectory_filenames[i_best_trajectory],
                                        body_filename,
                                        pan_tilt_filename,
                                        footprint_filename,
                                        transform_filename,
                                        number_of_plots_along_trajectory=0,
                                        plot_initial_footprint=True,
                                        footprint_scale=footprint_scale,
                                        offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization', 'test_visualize_pa_trajectory_planner', TestVisualizePAPlanner)
