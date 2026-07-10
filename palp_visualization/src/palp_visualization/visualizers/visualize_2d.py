import copy
import math
from typing import List

import geometry_msgs.msg
import grid_map_msgs.msg
import matplotlib
import matplotlib.pyplot as plt
import numpy
import numpy as np
from scipy.ndimage import rotate

from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
import nav_msgs.msg
from tf2_geometry_msgs import tf2_geometry_msgs
from tf.transformations import euler_from_quaternion

import rmc_control_msgs.msg

from palp_visualization.helpers import rmc_tf2_helpers, msgs_helpers
from palp_visualization.readers_writers import read_data_from_bag, read_write_pfm, read_data_from_yaml


def flip_axis(ax, x, y, offset=None):
    """flips axis depending on orientation of axis

    :param ax: axis
    :param x: array of values
    :param y: array of values
    :param offset:
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    # flipping the axis is intended, as frames in palp/gridmap and plt are rotated by 90 degrees
    x_flipped = [-1 * value + offset[1] for value in y]
    # if an image was drawn into ax, the y axis is 'upper' and points down, otherwise its 'lower' and points up
    orientation = -1 if len(ax.images) > 0 else 1
    y_flipped = [orientation * value + offset[0] for value in x]

    return x_flipped, y_flipped


def get_submap_mask(submap_info: grid_map_msgs.msg.GridMapInfo):
    """this function wasn't tested and the mapping from map to image x y is faulty"""
    return np.s_[int(submap_info.pose.position.y + np.floor(submap_info.length_y / 2)):
                 int(submap_info.pose.position.y - np.floor(submap_info.length_y / 2)),
                 int(submap_info.pose.position.x - np.floor(submap_info.length_x / 2)):
                 int(submap_info.pose.position.x + np.floor(submap_info.length_x / 2))]


def get_submap(cost_map, submap_info: grid_map_msgs.msg.GridMapInfo):
    cost_map_masked = numpy.empty(cost_map.shape)
    cost_map_masked[:] = np.nan

    m = get_submap_mask(submap_info)
    cost_map_masked[m] = cost_map[m]

    return cost_map_masked


def getWhiteCostMap(costmap):
    return np.zeros(costmap.shape)


def read_and_visualize_cost_map(ax, pfm_filename, cost_obst_cutoff=1.0):
    """visualizes the aggregated cost map (traversibility) and plots the plan into it

    :param pfm_filename: cost map as pfm file
    :param cost_obst_cutoff: infinite values are set to this value
    :return:
    """
    cost_map, _ = read_write_pfm.read_pfm(pfm_filename)
    visualize_cost_map(ax, cost_map, cost_obst_cutoff)


def visualize_array_as_map(ax, array, cmap=None, cost_obst_cutoff=1):
    if cmap is None:
        cmap = matplotlib.cm.get_cmap("binary", 256)

    # depending on the backend, we need to flip y axis for images, interpolation="nearest" keeps grid view of map
    ax.imshow(np.flip(array, 0), interpolation="nearest", cmap=cmap, vmin=0.0, vmax=cost_obst_cutoff, alpha=0.25)

    ax.set_yticks([], [])
    ax.set_xticks([], [])
    ax.set_xlim([0, array.shape[0] - 1])
    ax.set_ylim([array.shape[1] - 1, 0])
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["bottom"].set_visible(False)
    ax.spines["left"].set_visible(False)


def visualize_cost_map(ax, cost_map, cost_obst_cutoff=1.0):
    # mark obstacles as largest finite value to be plotted red
    cost_map[np.isinf(cost_map)] = cost_obst_cutoff

    # we use hsv colors for all plots. for the terrain, we map traversibility cost green to yellow to red (obstacles)
    hsv_256 = matplotlib.cm.get_cmap("hsv", 256)
    hsv_green = 0.0
    hsv_red = 0.3
    hsv_red_to_green = matplotlib.colors.ListedColormap(hsv_256(np.linspace(hsv_red, hsv_green, 256)))
    hsv_red_to_green.set_bad(color="lightgray")

    visualize_array_as_map(ax, cost_map, hsv_red_to_green, cost_obst_cutoff)


def read_and_visualize_map(ax, map_filename, extend_as_points):
    visualize_map(ax, plt.imread(map_filename), extend_as_points)


def visualize_map(ax, map, extend_as_points):
    map_flipped = np.flip(map, axis=0)
    ax.imshow(map_flipped, interpolation="nearest", extent=get_extend(extend_as_points), zorder=0)
    # this axis inversion is intended to not break the other plot functions orientations
    # plt.gca().invert_xaxis()
    plt.gca().invert_yaxis()
    ax.set_xticks([], [])
    ax.set_yticks([], [])
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["bottom"].set_visible(False)
    ax.spines["left"].set_visible(False)


def plot_plan(ax, path, offset=None, linewidth=2.0, color="black", linestyle='-'):
    if offset is None:
        offset = [0.0, 0.0]

    x = []
    y = []
    for pose in path.poses:
        x.append(pose.pose.position.x)
        y.append(pose.pose.position.y)

    x_flipped, y_flipped = flip_axis(ax, x, y, offset)
    ax.plot(x_flipped, y_flipped, linewidth=linewidth, color=color, linestyle=linestyle)


def read_and_plot_plan(ax, bag_filename, offset=None, linewidth=2.0):
    if offset is None:
        offset = [0.0, 0.0]

    path = read_data_from_bag.read_path_from_bag(bag_filename)
    plot_plan(ax, path, offset, linewidth)


def normalize_costs(costs):
    """
    Normalizes all feasible costs (>=0) to range [0, 1] and sets infeasible costs (<0) to -1
    :param costs: costs as numpy array
    :return: array of same dimensions as input array
    """
    non_negative_costs = costs[costs >= 0]
    if not non_negative_costs.any():
        return -1 * np.ones_like(costs)

    min_positive_cost = np.min(non_negative_costs)
    max_positive_cost = np.max(non_negative_costs)

    if np.isclose(min_positive_cost, max_positive_cost):
        normalized_costs = 0.5 * np.ones_like(costs)
    else:
        normalized_costs = (costs - min_positive_cost) / \
                           (max_positive_cost - min_positive_cost)

    normalized_costs[costs < 0] = -1

    return normalized_costs


def get_hsv_turquoise_to_pink_colormap():
    # we use hsv colors for all plots. trajectories cost are mapped small to large turquoise to pink
    hsv_256 = matplotlib.cm.get_cmap("hsv", 256)
    hsv_turquoise = 0.5
    hsv_pink = 0.9
    hsv_turquoise_to_pink = matplotlib.colors.ListedColormap(hsv_256(np.linspace(hsv_turquoise, hsv_pink, 256)))

    hsv_turquoise_to_pink.colors = hsv_turquoise_to_pink.colors[::-1]

    return hsv_turquoise_to_pink


def get_colors(costs, invalid_cost_comperator=(lambda c: c < 0.0), invalid_color="lightgray"):
    hsv_turquoise_to_pink = get_hsv_turquoise_to_pink_colormap()

    normalized_costs = normalize_costs(costs)
    colors = []
    for cost in normalized_costs:
        if invalid_cost_comperator(cost):
            color = invalid_color
        else:
            color = hsv_turquoise_to_pink(cost)

        colors.append(color)

    return colors


def get_trajectories_colors(trajectories_costs):
    return get_colors(trajectories_costs)


def get_intensities_colors(intensities):
    return get_colors(intensities, invalid_cost_comperator=(lambda c: c == 0.0))


def get_random_hsv_trajectory_colors(number_of_trajectories: int):
    hsv_turquoise_to_pink = get_hsv_turquoise_to_pink_colormap()

    np.random.seed(42)
    random_numbers = np.random.random(size=number_of_trajectories)

    return [hsv_turquoise_to_pink(number) for number in random_numbers]


def read_and_plot_trajectory(ax,
                             bag_filename,
                             trajectory_topic='trajectory',
                             linewidth=2.0,
                             linestyle='-',
                             color="black",
                             offset=None):
    if offset is None:
        offset = [0.0, 0.0]

    trajectory = read_data_from_bag.read_trajectory_from_bag(bag_filename, trajectory_topic)
    plot_trajectory(ax, trajectory, linewidth=linewidth, linestyle=linestyle, color=color, offset=offset)


def plot_trajectory(ax, trajectory, linewidth=2.0, linestyle="-", color="black", offset=None):
    if offset is None:
        offset = [0.0, 0.0]

    path = read_data_from_bag.get_path_from_trajectory(trajectory)
    x = []
    y = []
    for pose in path.poses:
        x.append(pose.pose.position.x)
        y.append(pose.pose.position.y)

    x_flipped, y_flipped = flip_axis(ax, x, y, offset)

    ax.plot(x_flipped, y_flipped, linewidth=linewidth, linestyle=linestyle, color=color)


def plot_points_into_map(ax, points_in_map_frame: geometry_msgs.msg.Point, color="black", linewidth=2.0, offset=None):
    if offset is None:
        offset = [0.0, 0.0]

    for point in points_in_map_frame:
        point_as_array = read_data_from_yaml.points_as_numpy_array(point)
        # for plotting, we need to draw an additional line from the last to the first foot
        point_as_array = np.vstack([point_as_array, point_as_array[0, :]])
        x = [value for value in point_as_array[:, 0]]
        y = [value for value in point_as_array[:, 1]]

        # flipping the axis is intended, as frames in palp/gridmap and plt are rotated by 90 degrees
        x_flipped, y_flipped = flip_axis(ax, x, y, offset=offset)

        ax.plot(x_flipped, y_flipped, linewidth=linewidth, color=color)


def transform_footprint_into_map_frame(footprint_in_robot_frame, pose_robot_frame_in_map_frame):
    transform_map_frame_to_robot_frame = rmc_tf2_helpers.get_transfrom_source_frame_to_target_frame(
        pose_robot_frame_in_map_frame, "robot")
    transform_robot_frame_to_map_frame = \
        rmc_tf2_helpers.get_inverse_of_transform_stamped(transform_map_frame_to_robot_frame)

    footprint_in_map_frame = []
    for foot in footprint_in_robot_frame:
        foot_as_point_stamped_in_map_frame = tf2_geometry_msgs.do_transform_point(
            PointStamped(point=foot), transform_robot_frame_to_map_frame)

        footprint_in_map_frame.append(foot_as_point_stamped_in_map_frame.point)

    return footprint_in_map_frame


def get_extend(rectangle_in_map_frame, offset=None):
    if offset is None:
        offset = [0, 0]

    min_x = np.nan
    max_x = np.nan
    min_y = np.nan
    max_y = np.nan
    for point in rectangle_in_map_frame:
        if np.isnan(min_x) or point.x < min_x:
            min_x = point.x
        if np.isnan(max_x) or point.x > max_x:
            max_x = point.x
        if np.isnan(min_y) or point.y < min_y:
            min_y = point.y
        if np.isnan(max_y) or point.y > max_y:
            max_y = point.y

    min_x_image_frame = -1 * max_y + offset[0]
    max_x_image_frame = -1 * min_y + offset[0]
    min_y_image_frame = -1 * max_x + offset[1]
    max_y_image_frame = -1 * min_x + offset[1]

    return [min_x_image_frame, max_x_image_frame, min_y_image_frame, max_y_image_frame]


def transform_body_footprint_into_image_frame(rectangle_in_robot_frame,
                                              pose_robot_frame_in_map_frame,
                                              offset=None):
    """
    Returns [left right bottom top], yaw to draw an image into the given rectangle
    """
    if offset is None:
        offset = [0, 0]

    rectangle_in_map_frame = transform_footprint_into_map_frame(rectangle_in_robot_frame,
                                                                pose_robot_frame_in_map_frame)

    extend = get_extend(rectangle_in_map_frame, offset)

    transform_map_frame_to_robot_frame = rmc_tf2_helpers.get_transfrom_source_frame_to_target_frame(
        pose_robot_frame_in_map_frame, "robot")
    transform_robot_frame_to_map_frame = \
        rmc_tf2_helpers.get_inverse_of_transform_stamped(transform_map_frame_to_robot_frame)

    (_, _, yaw) = euler_from_quaternion([transform_robot_frame_to_map_frame.transform.rotation.x,
                                         transform_robot_frame_to_map_frame.transform.rotation.y,
                                         transform_robot_frame_to_map_frame.transform.rotation.z,
                                         transform_robot_frame_to_map_frame.transform.rotation.w])

    yaw_image_frame = -1 * (math.pi + yaw)

    return extend, yaw_image_frame


def transform_pan_tilt_footprint_into_image_frame(rectangle_in_tcp_frame,
                                                  pan_tilt_angle,
                                                  transform_robot_frame_to_tcp_base_frame,
                                                  pose_robot_frame_in_map_frame,
                                                  offset=None):
    """
    Returns [left right bottom top], yaw to draw an image into the given rectangle
    """
    if offset is None:
        offset = [0, 0]

    rectangle_in_map_frame = transform_points_from_tcp_frame_to_map_frame(rectangle_in_tcp_frame,
                                                                          pan_tilt_angle,
                                                                          transform_robot_frame_to_tcp_base_frame,
                                                                          pose_robot_frame_in_map_frame)

    extend = get_extend(rectangle_in_map_frame, offset)

    transform_map_frame_to_robot_frame = rmc_tf2_helpers.get_transfrom_source_frame_to_target_frame(
        pose_robot_frame_in_map_frame, "robot")
    transform_robot_frame_to_map_frame = \
        rmc_tf2_helpers.get_inverse_of_transform_stamped(transform_map_frame_to_robot_frame)

    (_, _, yaw) = euler_from_quaternion([transform_robot_frame_to_map_frame.transform.rotation.x,
                                         transform_robot_frame_to_map_frame.transform.rotation.y,
                                         transform_robot_frame_to_map_frame.transform.rotation.z,
                                         transform_robot_frame_to_map_frame.transform.rotation.w])

    yaw_image_frame = -1 * (math.pi + yaw + pan_tilt_angle.pan)

    return extend, yaw_image_frame


def plot_robot_footprint(ax, path: nav_msgs.msg.Path, footprint_in_robot_frame, number_of_footprints_along_trajectory=0,
                         linewidth=2.0, offset=None, color='black', plot_initial_footprint=True):
    """plots the robot footprint along the trajectory

    :param ax:
    :param path: the robot's path
    :param footprint_in_robot_frame: the robot's footprint
    :param number_of_footprints_along_trajectory: number of footprints printed along the trajectory
    :param offset: offset between path frame and image frame
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    # we always plot the start and goal footprint and additionally a given number of footprints along the trajectory
    idx = np.round(np.linspace(0, len(path.poses) - 1, number_of_footprints_along_trajectory + 2)).astype(int)
    if not plot_initial_footprint:
        idx = idx[1:]

    footprints_along_trajectory_in_map_frame = []
    for i in idx:
        pose_robot_in_map_frame = path.poses[i]
        footprints_along_trajectory_in_map_frame.append(
            transform_footprint_into_map_frame(footprint_in_robot_frame, pose_robot_in_map_frame))

    plot_points_into_map(ax, footprints_along_trajectory_in_map_frame, linewidth=linewidth, offset=offset, color=color)


def plot_camera_frustrum_at_end_of_trajectory(ax,
                                              path: nav_msgs.msg.Path,
                                              pan_tilt_angles: List[rmc_control_msgs.msg.PantiltCmd],
                                              transform_robot_frame_to_tcp_base_frame: TransformStamped,
                                              camera_frustrum: List[geometry_msgs.msg.Point],
                                              linewidth=2.0,
                                              color="black",
                                              offset=None):
    """plots the robot footprint along the trajectory
    :param ax:
    :param path: the robot's path
    :param pan_tilt_angles:
    :param transform_robot_frame_to_tcp_base_frame:
    :param camera_frustrum: frustrum in tcp frame
    :param color
    :param offset: offset between path frame and image frame
    :return:
    """

    plot_camera_frustrum_at_index(ax,
                                  path,
                                  pan_tilt_angles,
                                  -1,
                                  transform_robot_frame_to_tcp_base_frame,
                                  camera_frustrum,
                                  color=color,
                                  linewidth=linewidth,
                                  offset=offset)


def get_transforms_tcp_frame_to_map_frame(pan_tilt_angle: rmc_control_msgs.msg.PantiltCmd,
                                          transform_robot_frame_to_tcp_base_frame: TransformStamped,
                                          pose_robot_frame_in_map_frame: geometry_msgs.msg.PoseStamped):
    pose_pan_tilt_in_tcp_base_frame = PoseStamped(
        # header=we don't write this field as we will no use it
        pose=msgs_helpers.get_pose(0.0, 0.0, 0.0, 0.0, pan_tilt_angle.tilt, pan_tilt_angle.pan))
    transform_tcp_base_frame_to_tcp_frame = rmc_tf2_helpers.get_transfrom_source_frame_to_target_frame(
        pose_pan_tilt_in_tcp_base_frame, "tcp")
    transform_tcp_frame_to_tcp_base_frame = \
        rmc_tf2_helpers.get_inverse_of_transform_stamped(transform_tcp_base_frame_to_tcp_frame)

    transform_tcp_base_frame_to_robot_frame = \
        rmc_tf2_helpers.get_inverse_of_transform_stamped(transform_robot_frame_to_tcp_base_frame)

    transform_map_frame_to_robot_frame = rmc_tf2_helpers.get_transfrom_source_frame_to_target_frame(
        pose_robot_frame_in_map_frame, "robot")
    transform_robot_frame_to_map_frame = \
        rmc_tf2_helpers.get_inverse_of_transform_stamped(transform_map_frame_to_robot_frame)

    transforms_tcp_frame_to_map_frame = [transform_tcp_frame_to_tcp_base_frame,
                                         transform_tcp_base_frame_to_robot_frame,
                                         transform_robot_frame_to_map_frame]

    return transforms_tcp_frame_to_map_frame


def transform_points_from_tcp_frame_to_map_frame(
        points_in_tcp_frame: List[geometry_msgs.msg.Point],
        pan_tilt_angle: rmc_control_msgs.msg.PantiltCmd,
        transform_robot_frame_to_tcp_base_frame: geometry_msgs.msg.TransformStamped,
        pose_robot_frame_in_map_frame: geometry_msgs.msg.PoseStamped) -> List[geometry_msgs.msg.Point]:
    transforms_tcp_frame_to_map_frame = get_transforms_tcp_frame_to_map_frame(
        pan_tilt_angle, transform_robot_frame_to_tcp_base_frame, pose_robot_frame_in_map_frame)

    points_in_map_frame = []
    for point in points_in_tcp_frame:
        point_in_map_frame_as_point = point
        for transform in transforms_tcp_frame_to_map_frame:
            point_in_map_frame_as_point_stamped = tf2_geometry_msgs.do_transform_point(
                PointStamped(point=point_in_map_frame_as_point), transform)
            point_in_map_frame_as_point = point_in_map_frame_as_point_stamped.point

        points_in_map_frame.append(point_in_map_frame_as_point)

    return points_in_map_frame


def plot_camera_frustrum(ax,
                         pose: geometry_msgs.msg.PoseStamped,
                         pan_tilt_angles: rmc_control_msgs.msg.PantiltCmd,
                         transform_robot_frame_to_tcp_base_frame: TransformStamped,
                         camera_frustrum: List[geometry_msgs.msg.Point],
                         linewidth=2.0, color="black", offset=None):
    """plots the robot footprint along the trajectory
    :param ax:
    :param pose: the robot's pose
    :param pan_tilt_angles:
    :param transform_robot_frame_to_tcp_base_frame:
    :param camera_frustrum: frustrum in tcp frame
    :param color
    :param offset: offset between path frame and image frame
    :return:
    """

    if offset is None:
        offset = [0.0, 0.0]

    # we only plot the last frustrum, as only here its evaluated
    camera_frustum_in_map_frame = transform_points_from_tcp_frame_to_map_frame(
        camera_frustrum, pan_tilt_angles, transform_robot_frame_to_tcp_base_frame, pose)

    plot_points_into_map(ax, [camera_frustum_in_map_frame], linewidth=linewidth, color=color, offset=offset)


def read_and_plot_camera_frustrum_at_end_of_trajectory(ax,
                                                       full_body_trajectory_bag_filename,
                                                       transform_bag_file,
                                                       frustrum_yaml_filename,
                                                       color="black", linewidth=2.0, offset=None):
    """plots the camera frustrum at the last pose in the trajectory
    :param full_body_trajectory_bag_filename: bag containing the full body trajectory
    :param transform_bag_file: bag containing the static transform robot frame to tcp base frame
    :param frustrum_yaml_filename: yaml file containing the footprint
    :param color
    :param offset: offset between path frame and image frame
    """
    read_and_plot_camera_frustrum_at_index(ax,
                                           full_body_trajectory_bag_filename,
                                           -1,
                                           transform_bag_file,
                                           frustrum_yaml_filename,
                                           color=color,
                                           linewidth=linewidth,
                                           offset=offset)


def read_and_plot_camera_frustrum_at_start_of_trajectory(ax,
                                                         full_body_trajectory_bag_filename,
                                                         transform_bag_file,
                                                         frustrum_yaml_filename,
                                                         color="black", linewidth=2.0, offset=None):
    """plots the camera frustrum at the first pose in the trajectory
    :param full_body_trajectory_bag_filename: bag containing the full body trajectory
    :param transform_bag_file: bag containing the static transform robot frame to tcp base frame
    :param frustrum_yaml_filename: yaml file containing the footprint
    :param color
    :param offset: offset between path frame and image frame
    """
    read_and_plot_camera_frustrum_at_index(ax,
                                           full_body_trajectory_bag_filename,
                                           0,
                                           transform_bag_file,
                                           frustrum_yaml_filename,
                                           color=color,
                                           linewidth=linewidth,
                                           offset=offset)


def plot_camera_frustrum_at_start_of_trajectory(ax,
                                                full_body_trajectory,
                                                transform_robot_frame_to_tcp_base_frame,
                                                camera_frustrum,
                                                color="black", linewidth=2.0, offset=None):
    """plots the camera frustrum at the first pose in the trajectory
    :param full_body_trajectory: bag containing the full body trajectory
    :param transform_robot_frame_to_tcp_base_frame: bag containing the static transform robot frame to tcp base frame
    :param camera_frustrum: the frustrum
    :param color
    :param offset: offset between path frame and image frame
    """
    path, pan_tilt_angles = \
        read_data_from_bag.get_path_and_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory)

    plot_camera_frustrum_at_index(ax,
                                  path,
                                  pan_tilt_angles,
                                  0,
                                  transform_robot_frame_to_tcp_base_frame,
                                  camera_frustrum,
                                  color=color,
                                  linewidth=linewidth,
                                  offset=offset)


def read_and_plot_camera_frustrum_at_index(ax,
                                           full_body_trajectory_bag_filename,
                                           index,
                                           transform_bag_file,
                                           frustrum_yaml_filename,
                                           color="black", linewidth=2.0, offset=None):
    """plots the camera frustrum at the last pose in the trajectory
    :param full_body_trajectory_bag_filename: bag containing the full body trajectory
    :param transform_bag_file: bag containing the static transform robot frame to tcp base frame
    :param frustrum_yaml_filename: yaml file containing the footprint
    :param color
    :param offset: offset between path frame and image frame
    """
    if offset is None:
        offset = [0.0, 0.0]

    path, pan_tilt_angles = \
        read_data_from_bag.read_full_body_trajectory_as_path_and_pan_tilt_from_bag(full_body_trajectory_bag_filename)
    transform_robot_frame_to_tcp_base_frame = read_data_from_bag.read_transform_from_bag(transform_bag_file)
    camera_frustrum = read_data_from_yaml.read_frustrum_as_points_from_yaml(frustrum_yaml_filename)

    plot_camera_frustrum_at_index(ax,
                                  path,
                                  pan_tilt_angles,
                                  index,
                                  transform_robot_frame_to_tcp_base_frame,
                                  camera_frustrum,
                                  color=color,
                                  linewidth=linewidth,
                                  offset=offset)


def plot_camera_frustrum_at_index(ax,
                                  path: nav_msgs.msg.Path,
                                  pan_tilt_angles: List[rmc_control_msgs.msg.PantiltCmd],
                                  index: int,
                                  transform_robot_frame_to_tcp_base_frame: TransformStamped,
                                  camera_frustrum: List[geometry_msgs.msg.Point],
                                  linewidth=2.0, color="black", offset=None):
    """plots the robot footprint along the trajectory
    :param ax:
    :param path: the robot's path
    :param pan_tilt_angles:
    :param index the index in the trajectory for which to plot the frustrum
    :param transform_robot_frame_to_tcp_base_frame:
    :param camera_frustrum: frustrum in tcp frame
    :param color
    :param offset: offset between path frame and image frame
    :return:
    """

    plot_camera_frustrum(ax,
                         path.poses[index],
                         pan_tilt_angles[index],
                         transform_robot_frame_to_tcp_base_frame,
                         camera_frustrum,
                         linewidth=linewidth, color=color, offset=offset)


def plot_body_top_down_view(ax,
                            path: nav_msgs.msg.Path,
                            top_down_view,
                            footprint_in_robot_frame: List[geometry_msgs.msg.Point],
                            number_of_plots_along_trajectory=0,
                            plot_initial_footprint=True,
                            plot_initial_footprint_only=False,
                            offset=None):
    """plots the robot footprint along the trajectory

    :param ax:
    :param path: the robot's path
    :param footprint_in_robot_frame: the top down view's footprint
    :param number_of_plots_along_trajectory: number of plots printed along the trajectory
    :param offset: offset between path frame and image frame
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    # we always plot the start and goal footprint and additionally a given number of footprints along the trajectory
    idx = np.round(np.linspace(0, len(path.poses) - 1, number_of_plots_along_trajectory + 2)).astype(int)
    if not plot_initial_footprint:
        idx = idx[1:]

    if plot_initial_footprint_only:
        idx = [0]

    for i in idx:
        pose_robot_in_map_frame = path.poses[i]
        extend, yaw_image_frame = transform_body_footprint_into_image_frame(footprint_in_robot_frame,
                                                                            pose_robot_in_map_frame,
                                                                            offset)
        top_down_view_rotated = rotate(top_down_view, np.degrees(yaw_image_frame))
        ax.imshow(top_down_view_rotated, interpolation="nearest", extent=extend, zorder=10)


def plot_pan_tilt_top_down_view(ax,
                                path: nav_msgs.msg.Path,
                                pan_tilt_angles,
                                transform_robot_frame_to_tcp_base_frame,
                                top_down_view,
                                footprint_in_robot_frame: List[geometry_msgs.msg.Point],
                                number_of_plots_along_trajectory=0,
                                plot_initial_footprint=True,
                                plot_initial_footprint_only=False,
                                offset=None):
    """plots the robot footprint along the trajectory

    :param ax:
    :param path: the robot's path
    :param pan_tilt_angles:
    :param transform_robot_frame_to_tcp_base_frame:
    :param top_down_view:
    :param footprint_in_robot_frame: the top down view's footprint
    :param number_of_plots_along_trajectory: number of plots printed along the trajectory
    :param offset: offset between path frame and image frame
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    # we always plot the start and goal footprint and additionally a given number of footprints along the trajectory
    idx = np.round(np.linspace(0, len(path.poses) - 1, number_of_plots_along_trajectory + 2)).astype(int)
    if not plot_initial_footprint:
        idx = idx[1:]

    if plot_initial_footprint_only:
        idx = [0]

    for i in idx:
        pose_robot_in_map_frame = path.poses[i]
        extend, yaw_image_frame = transform_pan_tilt_footprint_into_image_frame(footprint_in_robot_frame,
                                                                                pan_tilt_angles[i],
                                                                                transform_robot_frame_to_tcp_base_frame,
                                                                                pose_robot_in_map_frame,
                                                                                offset)
        top_down_view_rotated = rotate(top_down_view, np.degrees(yaw_image_frame))
        ax.imshow(top_down_view_rotated, interpolation="nearest", extent=extend, zorder=10)


def read_and_plot_full_body_trajectory(ax,
                                       full_body_trajectory_bag_filename,
                                       transform_bag_file,
                                       frustrum_yaml_filename,
                                       color="black",
                                       offset=None,
                                       linewidth_trajectory=2.0,
                                       linewidth_frustrum=2.0,
                                       footprint_scale=1.0):
    """plots the camera frustrum at the last pose in the trajectory
    :param full_body_trajectory_bag_filename: bag containing the full body trajectory
    :param transform_bag_file: bag containing the static transform robot frame to tcp base frame
    :param frustrum_yaml_filename: yaml file containing the footprint
    :param color
    :param offset: offset between path frame and image frame
    """
    if offset is None:
        offset = [0.0, 0.0]

    trajectory = read_data_from_bag.read_trajectory_from_bag(full_body_trajectory_bag_filename, "full_body_trajectory")
    plot_trajectory(ax, trajectory, linewidth=linewidth_trajectory, color=color, offset=offset)

    path, pan_tilt_angles = read_data_from_bag.read_full_body_trajectory_as_path_and_pan_tilt_from_bag(
        full_body_trajectory_bag_filename)
    transform_robot_frame_to_tcp_base_frame = read_data_from_bag.read_transform_from_bag(transform_bag_file)
    transform_robot_frame_to_tcp_base_frame = scale_transform(transform_robot_frame_to_tcp_base_frame, footprint_scale)
    camera_frustrum = read_data_from_yaml.read_frustrum_as_points_from_yaml(frustrum_yaml_filename)
    plot_camera_frustrum_at_end_of_trajectory(ax,
                                              path,
                                              pan_tilt_angles,
                                              transform_robot_frame_to_tcp_base_frame,
                                              camera_frustrum,
                                              linewidth=linewidth_frustrum,
                                              color=color,
                                              offset=offset)


def plot_full_body_trajectory(ax,
                              full_body_trajectory,
                              transform_robot_frame_to_tcp_base_frame,
                              camera_frustrum,
                              color="black", offset=None, linewidth_trajectory=2.0, linewidth_frustrum=2.0):
    if offset is None:
        offset = [0.0, 0.0]

    plot_trajectory(ax,
                    full_body_trajectory,
                    color=color,
                    linewidth=linewidth_trajectory,
                    offset=offset)

    path, pan_tilt_angles = \
        read_data_from_bag.get_path_and_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory)

    plot_camera_frustrum_at_end_of_trajectory(ax,
                                              path,
                                              pan_tilt_angles,
                                              transform_robot_frame_to_tcp_base_frame,
                                              camera_frustrum,
                                              linewidth=linewidth_frustrum,
                                              color=color,
                                              offset=offset)


def read_and_plot_lru_top_down_view(ax,
                                    full_body_trajectory_bag_filename,
                                    body_filename,
                                    pan_tilt_filename,
                                    footprint_yaml_filename,
                                    transform_bag_file,
                                    number_of_plots_along_trajectory=0,
                                    offset=None,
                                    plot_initial_footprint=True,
                                    footprint_scale=1.0):
    """plots the robot footprint along the trajectory
    """
    if offset is None:
        offset = [0.0, 0.0]

    path, pan_tilt_angles = read_data_from_bag.read_full_body_trajectory_as_path_and_pan_tilt_from_bag(
        full_body_trajectory_bag_filename)

    body_top_down_view = plt.imread(body_filename)
    body_footprint_in_robot_frame = read_data_from_yaml.read_body_footprint_as_points_from_yaml(footprint_yaml_filename)

    pan_tilt_top_down_view = plt.imread(pan_tilt_filename)
    pan_tilt_footprint_in_robot_frame = \
        read_data_from_yaml.read_pan_tilt_footprint_as_points_from_yaml(footprint_yaml_filename)
    transform_robot_frame_to_tcp_base_frame = read_data_from_bag.read_transform_from_bag(transform_bag_file)

    plot_lru_top_down_view(ax,
                           path,
                           pan_tilt_angles,
                           transform_robot_frame_to_tcp_base_frame,
                           body_top_down_view,
                           body_footprint_in_robot_frame,
                           pan_tilt_top_down_view,
                           pan_tilt_footprint_in_robot_frame,
                           number_of_plots_along_trajectory=number_of_plots_along_trajectory,
                           plot_initial_footprint=plot_initial_footprint,
                           footprint_scale=footprint_scale,
                           offset=offset)


def plot_lru_top_down_view(ax,
                           path: nav_msgs.msg.Path,
                           pan_tilt_angles,
                           transform_robot_frame_to_tcp_base_frame,
                           body_top_down_view,
                           body_footprint_in_robot_frame: List[geometry_msgs.msg.Point],
                           pan_tilt_top_down_view,
                           pan_tilt_footprint_in_robot_frame: List[geometry_msgs.msg.Point],
                           number_of_plots_along_trajectory=0,
                           plot_initial_footprint=True,
                           plot_initial_footprint_only=False,
                           footprint_scale=1.0,
                           offset=None):

    body_footprint_in_robot_frame = scale_footprint(body_footprint_in_robot_frame, footprint_scale)
    plot_body_top_down_view(ax,
                            path,
                            body_top_down_view,
                            body_footprint_in_robot_frame,
                            number_of_plots_along_trajectory,
                            plot_initial_footprint=plot_initial_footprint,
                            plot_initial_footprint_only=plot_initial_footprint_only,
                            offset=offset)

    pan_tilt_footprint_in_robot_frame = scale_footprint(pan_tilt_footprint_in_robot_frame, footprint_scale)
    transform_robot_frame_to_tcp_base_frame = scale_transform(transform_robot_frame_to_tcp_base_frame, footprint_scale)
    plot_pan_tilt_top_down_view(ax,
                                path,
                                pan_tilt_angles,
                                transform_robot_frame_to_tcp_base_frame,
                                pan_tilt_top_down_view,
                                pan_tilt_footprint_in_robot_frame,
                                number_of_plots_along_trajectory,
                                plot_initial_footprint=plot_initial_footprint,
                                plot_initial_footprint_only=plot_initial_footprint_only,
                                offset=offset)


def scale_footprint(footprint, scale):
    for point in footprint:
        point.x = scale * point.x
        point.y = scale * point.y

    return footprint


def scale_transform(transform, scale):
    transform_scaled = copy.deepcopy(transform)
    transform_scaled.transform.translation.x = scale * transform.transform.translation.x
    transform_scaled.transform.translation.y = scale * transform.transform.translation.y
    transform_scaled.transform.translation.z = scale * transform.transform.translation.z

    return transform_scaled


def plot_goal(ax, goal, offset=None, linewidth=1.0, markersize=10, color="pink"):
    if offset is None:
        offset = [0.0, 0.0]

    # flipping the axis is intended, as frames in palp/gridmap and plt are rotated by 90 degrees
    x_flipped, y_flipped = flip_axis(ax, [goal.position.x], [goal.position.y], offset)

    ax.plot(x_flipped, y_flipped, linewidth=linewidth, markersize=markersize, color=color, marker="*", fillstyle="full")


def plot_goal_region(ax, goal, radius, offset=None, linewidth=1.0, color="pink"):
    if offset is None:
        offset = [0.0, 0.0]

    # flipping the axis is intended, as frames in palp/gridmap and plt are rotated by 90 degrees
    x_flipped, y_flipped = flip_axis(ax, [goal.position.x], [goal.position.y], offset)

    circle = matplotlib.patches.Circle([x_flipped, y_flipped], radius,
                                       linewidth=linewidth, edgecolor=color, facecolor='none')
    ax.add_patch(circle, zorder=10)


def plot_start(ax, goal, offset=None):
    if offset is None:
        offset = [0.0, 0.0]

    # flipping the axis is intended, as frames in palp/gridmap and plt are rotated by 90 degrees
    ax.plot(goal.position.y + offset[1], -1 * goal.position.x + offset[0],
            markersize=10, color="cyan", marker="*", fillstyle="full")


def plot_feature_map(ax, feature_map, offset=None, marker="o", markersize=1.0, fillstyle="none", color="black"):
    if offset is None:
        offset = [0.0, 0.0]

    feature_map_xyz, feature_map_intensities = read_data_from_bag.point_cloud_as_numpy_array(feature_map)
    if color is None:
        color = get_intensities_colors(feature_map_intensities)

    x_flipped, y_flipped = flip_axis(ax, feature_map_xyz[:, 0], feature_map_xyz[:, 1], offset)

    # this line is needed to ensure that the color vector is not used per point
    if len(x_flipped) == len(color):
        color = [color] * len(x_flipped)

    ax.scatter(x_flipped,
               y_flipped,
               marker=marker,
               s=markersize,
               c=color,
               cmap=get_hsv_turquoise_to_pink_colormap())


def read_and_plot_feature_map(ax,
                              bag_filename,
                              offset=None,
                              marker="o",
                              markersize=0.1,
                              fillstyle="none",
                              color="black"):

    feature_map = read_data_from_bag.read_feature_map_from_bag(bag_filename)
    plot_feature_map(ax,
                     feature_map,
                     offset=offset,
                     marker=marker,
                     markersize=markersize,
                     fillstyle=fillstyle,
                     color=color)


def visualize_cost_map_and_plot_plan(ax, pfm_filename, bag_filename, cost_obst_cutoff=1.0, offset=None):
    """visualizes the aggregated cost map (traversibility) and plots the plan into it

    :param ax
    :param pfm_filename: cost map as pfm file
    :param bag_filename: bag containing the plan
    :param cost_obst_cutoff: infinite values are set to this value
    :param offset: offset between path frame and image frame
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    read_and_visualize_cost_map(ax, pfm_filename, cost_obst_cutoff)
    read_and_plot_plan(ax, bag_filename, offset)


def read_and_visualize_cost_map_and_plot_trajectory(ax,
                                                    pfm_filename,
                                                    bag_filename,
                                                    cost_obst_cutoff=1.0,
                                                    offset=None,
                                                    trajectory_color=None,
                                                    trajectory_topic='trajectory'):
    """visualizes the aggregated cost map (traversibility) and plots the plan into it

    :param ax
    :param pfm_filename: cost map as pfm file
    :param bag_filename: bag containing the trajectory
    :param cost_obst_cutoff: infinite values are set to this value
    :param offset: offset between path frame and image frame
    :param trajectory_color: color of trajectory
    :param trajectory_topic: topic of trajectory in bag
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    if trajectory_color is None:
        trajectory_color = "black"

    read_and_visualize_cost_map(ax, pfm_filename, cost_obst_cutoff)
    read_and_plot_trajectory(
        ax, bag_filename, trajectory_topic=trajectory_topic, color=trajectory_color, offset=offset)


def read_and_plot_robot_footprint(ax,
                                  bag_filename,
                                  yaml_filename,
                                  number_of_footprints_along_trajectory=0,
                                  offset=None,
                                  trajectory_topic='trajectory',
                                  linewidth=2.0,
                                  color='black',
                                  plot_initial_footprint=True,
                                  footprint_scale=1.0):
    """plots the robot footprint along the trajectory
    :param ax:
    :param bag_filename: bag containing the trajectory
    :param yaml_filename: yaml file containing the footprint
    :param number_of_footprints_along_trajectory: number of footprints printed along the trajectory
    :param offset: offset between path frame and image frame
    :param trajectory_topic: topic of trajectory in bag
    :return:
    """
    if offset is None:
        offset = [0.0, 0.0]

    footprint_in_robot_frame = read_data_from_yaml.read_body_footprint_as_points_from_yaml(yaml_filename)
    footprint_in_robot_frame = scale_footprint(footprint_in_robot_frame, footprint_scale)
    path = read_data_from_bag.read_trajectory_as_path_from_bag(bag_filename, topic=trajectory_topic)

    plot_robot_footprint(ax,
                         path,
                         footprint_in_robot_frame,
                         number_of_footprints_along_trajectory,
                         offset=offset,
                         linewidth=linewidth,
                         color=color,
                         plot_initial_footprint=plot_initial_footprint)
