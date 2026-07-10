#!/usr/bin/env python3
from palp_visualization.readers_writers.read_data_from_bag import get_cost_from_trajectory, \
    read_full_body_trajectory_from_bag, read_pa_trajectory_planner_L_shaped_regression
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


class TestVisualizeOccupancyFeatureMap3D(unittest.TestCase):
    def test_visualize_occupancy_feature_map_3D_co_visibility(self):
        map_filename = get_full_data_input_name("grid_map_without_obstacles.pfm")
        L_shaped_feature_map_filename = get_full_data_input_name("L_shaped_feature_map.bag")
        footprint_filename = get_full_data_input_name("default_footprint.yaml")
        frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
        transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")

        prepared_feature_map_filename = \
            get_full_data_output_name("occupancy_feature_map_3D_co_visibility_test_prepared_feature_map.bag")
        feature_map_filename = \
            get_full_data_output_name("occupancy_feature_map_3D_co_visibility_test_feature_map.bag")
        full_body_trajectory_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name("occupancy_feature_map_3D_co_visibility_test_trajectories_*.bag"))])
        self.assertEqual(len(full_body_trajectory_filenames), 5)
        feature_map_filenames = sorted([filename for filename in glob.glob(
            get_full_data_output_name(
                "occupancy_feature_map_3D_co_visibility_test_co_visible_feature_map_*.bag"))])
        self.assertEqual(len(feature_map_filenames), 5)

        output_figure_filename = get_full_data_visualization_output_name("occupancy_feature_map_3D_test.png")

        fig = plt.figure()
        plt.clf()
        # fig.canvas.set_window_title("Co-Visibility Cost Function Test")
        ax = plt.gca()

        offset = [100, 100]

        read_and_visualize_cost_map(ax, map_filename)
        read_and_plot_feature_map(ax, feature_map_filename, offset=offset, markersize=0.5)
        read_and_plot_feature_map(ax, prepared_feature_map_filename, offset=offset, markersize=1.0)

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
                enumerate(zip(full_body_trajectory_filenames, feature_map_filenames, trajectory_colors)):

            read_and_plot_feature_map(ax, feature_map_filename, offset=offset, color=color, markersize=0.5)

            read_and_plot_camera_frustrum_at_end_of_trajectory(ax,
                                                               full_body_trajectory_filename,
                                                               transform_filename,
                                                               frustrum_filename,
                                                               color=color,
                                                               offset=offset)

        ax.set_xlim([50, 150])
        ax.set_ylim([125, 25])

        plt.savefig(output_figure_filename, bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()

    def test_visualize_occupancy_feature_map_3D_L_shaped_regression(self):
        test_name = "occupancy_feature_map_3D_L_shaped_regression_test"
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
        robot_centric_feature_maps = test_data["robot_centric_feature_maps"]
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

        for i, (full_body_trajectory, robot_centric_feature_map, co_visible_feature_map, color) in \
                enumerate(zip(full_body_trajectories,
                              robot_centric_feature_maps,
                              co_visible_feature_maps,
                              trajectory_colors)):

            plot_trajectory(ax,
                            full_body_trajectory,
                            color=color,
                            offset=offset)

            # plot_feature_map(ax, robot_centric_feature_map, offset=offset)
            plot_feature_map(
                ax, co_visible_feature_map, offset=offset, color=color, markersize=.5)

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
            for i, (prepared_feature_map,
                    full_body_trajectory,
                    robot_centric_feature_map,
                    co_visible_feature_map,
                    color) in \
                    enumerate(zip(prepared_feature_maps,
                                  full_body_trajectories,
                                  robot_centric_feature_maps,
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

                # plot_feature_map(ax, robot_centric_feature_map, offset=offset, markersize=0.5)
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
                    'test_visualize_occupancy_feature_map_3D',
                    TestVisualizeOccupancyFeatureMap3D)
