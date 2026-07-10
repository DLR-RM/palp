import collections
from typing import List

import rospy
from matplotlib import pyplot as plt
import numpy as np

import geometry_msgs.msg
import nav_msgs.msg
import rmc_control_msgs.msg
import rosbag
import sensor_msgs.msg
from sensor_msgs import point_cloud2
import trajectory_msgs.msg
import tf

from palp_visualization.readers_writers.paths import *
from palp_visualization.helpers.msgs_helpers import get_ground_based_robot_pose
from palp_visualization.helpers.rmc_tf2_helpers import get_transform_stamped, \
    get_pose_of_target_frame_in_source_frame
from palp_visualization.readers_writers import read_write_pfm, read_data_from_yaml


def read_topic_from_bag(bag_filename, topic):
    bag = rosbag.Bag(bag_filename)
    for topic, msg, t in bag.read_messages(topics=[topic]):
        pass
    bag.close()

    return msg


def read_feature_map_from_bag(bag_filename, topic='feature_map'):
    return read_topic_from_bag(bag_filename, topic)


def read_transform_from_bag(bag_filename, topic='transform'):
    return read_topic_from_bag(bag_filename, topic)


def read_path_from_bag(bag_filename, topic='plan'):
    return read_topic_from_bag(bag_filename, topic)


def read_trajectory_from_bag(bag_filename, topic='trajectory'):
    return read_topic_from_bag(bag_filename, topic)


def read_full_body_trajectory_from_bag(bag_filename, topic='full_body_trajectory'):
    return read_topic_from_bag(bag_filename, topic)


def read_trajectory_as_path_from_bag(bag_filename, topic='trajectory'):
    trajectory = read_topic_from_bag(bag_filename, topic)

    return get_path_from_trajectory(trajectory)


def read_full_body_trajectory_as_path_and_pan_tilt_from_bag(bag_filename, topic='full_body_trajectory'):
    full_body_trajectory = read_topic_from_bag(bag_filename, topic)

    return get_path_and_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory)


def stack_all_explored(all_explored_flat):
    all_explored_stamped = {}
    for trajectory in all_explored_flat:
        if trajectory.header.stamp not in all_explored_stamped:
            all_explored_stamped[trajectory.header.stamp] = [trajectory]
        else:
            all_explored_stamped[trajectory.header.stamp].append(trajectory)

    all_explored_stamped = collections.OrderedDict(sorted(all_explored_stamped.items()))

    all_explored_indexed = []
    for key in all_explored_stamped:
        all_explored_indexed.append(all_explored_stamped[key])

    return all_explored_indexed


def get_path_from_trajectory(trajectory: trajectory_msgs.msg.JointTrajectory):
    path = nav_msgs.msg.Path()
    path.header = trajectory.header
    for trajectory_point in trajectory.points:
        pose = get_ground_based_robot_pose(trajectory_point.positions[0],
                                           trajectory_point.positions[1],
                                           trajectory_point.positions[2])
        pose_stamped = geometry_msgs.msg.PoseStamped(pose=pose, header=trajectory.header)
        path.poses.append(pose_stamped)

    return path


def read_pa_trajectory_planner_L_shaped_regression(result_bag_filename):
    map_filename = get_full_data_input_name("grid_map_without_obstacles.pfm")
    L_shaped_feature_map_filename = get_full_data_input_name("L_shaped_feature_map.bag")

    body_filename = get_full_data_input_name("lru_body_without_background.png")
    pan_tilt_filename = get_full_data_input_name("pan_tilt_without_background.png")
    footprint_filename = get_full_data_input_name("default_footprint.yaml")
    frustrum_filename = get_full_data_input_name("default_camera_frustrum.yaml")
    transform_filename = get_full_data_input_name("default_transform_robot_frame_to_tcp_base_frame.bag")

    cost_map, _ = read_write_pfm.read_pfm(map_filename)
    feature_map = read_feature_map_from_bag(L_shaped_feature_map_filename)

    body_top_down_view = plt.imread(body_filename)
    body_footprint_in_robot_frame = read_data_from_yaml.read_body_footprint_as_points_from_yaml(footprint_filename)
    pan_tilt_top_down_view = plt.imread(pan_tilt_filename)
    pan_tilt_footprint_in_robot_frame = \
        read_data_from_yaml.read_pan_tilt_footprint_as_points_from_yaml(footprint_filename)
    camera_frustrum = read_data_from_yaml.read_frustrum_as_points_from_yaml(frustrum_filename)
    transform_robot_frame_to_tcp_base_frame = read_transform_from_bag(transform_filename)

    bag_filename = get_full_data_output_name(result_bag_filename)

    path = None
    all_explored_flat = []
    full_body_trajectories = []
    robot_centric_feature_maps = []
    prepared_feature_maps = []
    co_visible_feature_maps = []
    with rosbag.Bag(bag_filename) as bag:
        for topic, msg, t in bag.read_messages(
                topics=["plan",
                        "robot_centric_feature_map",
                        "prepared_feature_map",
                        "all_explored",
                        "full_body_trajectory",
                        "co_visible_feature_map"]):
            if topic == "plan":
                path = msg
            elif topic == "all_explored":
                all_explored_flat.append(msg)
            elif topic == "full_body_trajectory":
                full_body_trajectories.append(msg)
            elif topic == "robot_centric_feature_map":
                robot_centric_feature_maps.append(msg)
            elif topic == "prepared_feature_map":
                prepared_feature_maps.append(msg)
            elif topic == "co_visible_feature_map":
                co_visible_feature_maps.append(msg)
            else:
                raise

        all_explored = stack_all_explored(all_explored_flat)

        return {'cost_map': cost_map,
                'feature_map': feature_map,
                'body_footprint_in_robot_frame': body_footprint_in_robot_frame,
                'body_top_down_view': body_top_down_view,
                'pan_tilt_footprint_in_robot_frame': pan_tilt_footprint_in_robot_frame,
                'pan_tilt_top_down_view': pan_tilt_top_down_view,
                'transform_robot_frame_to_tcp_base_frame': transform_robot_frame_to_tcp_base_frame,
                'camera_frustrum': camera_frustrum,
                'path': path,
                'all_explored': all_explored,
                'full_body_trajectories': full_body_trajectories,
                'robot_centric_feature_maps': robot_centric_feature_maps,
                'prepared_feature_maps': prepared_feature_maps,
                'co_visible_feature_maps': co_visible_feature_maps}


def remove_robot_id(input_string, robot_id):
    index = input_string.find(robot_id)

    if index != -1:
        return input_string[index + len(robot_id) + 1:]
    else:
        return input_string


def get_data_from_bag(bag_filename, robot_id):
    data = {}
    with rosbag.Bag(bag_filename) as bag:
        for topic, msg, t in bag.read_messages():
            if topic in ['/tf', '/tf_static']:
                continue

            topic_without_robot_id = remove_robot_id(topic, robot_id)
            if topic_without_robot_id not in data:
                data[topic_without_robot_id] = []
            data[topic_without_robot_id].append((msg, t))

    return data


def get_transforms_from_bag(bag_filename):
    tf_transformer = tf.Transformer(True, rospy.Duration(3600.0))
    first_tf_stamp = None
    last_tf_stamp = None
    with rosbag.Bag(bag_filename) as bag:
        for topic, msg, t in bag.read_messages():
            if topic not in ['/tf', '/tf_static']:
                continue

            if first_tf_stamp is None:
                first_tf_stamp = t
            last_tf_stamp = t

            for msg_tf in msg.transforms:
                tf_transformer.setTransform(msg_tf)

    return tf_transformer, first_tf_stamp, last_tf_stamp


def get_robot_poses_from_bag(bag_filename, global_frame, robot_frame, rate=1):
    tf_transformer, first_tf_stamp, last_tf_stamp = get_transforms_from_bag(bag_filename)

    t = first_tf_stamp
    robot_poses = []
    while t < last_tf_stamp:
        trans, rot = tf_transformer.lookupTransform(robot_frame, global_frame, t)
        transform_stamped_global_frame_to_robot_frame = \
            get_transform_stamped(trans, rot, robot_frame, global_frame, t)
        pose_stamped_of_robot_frame_in_source_frame = \
            get_pose_of_target_frame_in_source_frame(transform_stamped_global_frame_to_robot_frame)

        robot_poses.append(pose_stamped_of_robot_frame_in_source_frame)

        t += rospy.Duration(1.0 / rate)

    return robot_poses


def populate_path_from_poses(poses):
    path = nav_msgs.msg.Path()
    path.header = poses[0].header
    path.poses = poses

    return path


def point_cloud_as_numpy_array(point_cloud: sensor_msgs.msg.PointCloud2) -> np.ndarray:
    if point_cloud.width == 0 or point_cloud.height == 0:
        return np.empty([0, 3]), np.empty([0, 1])

    point_cloud_as_array = np.asarray(list(point_cloud2.read_points(point_cloud, skip_nans=True)))
    point_cloud_xyz = point_cloud_as_array[:, 0:3]
    point_cloud_intensities = point_cloud_as_array[:, 3]

    return point_cloud_xyz, point_cloud_intensities


def get_cost_from_trajectory(trajectory: trajectory_msgs.msg.JointTrajectory,
                             respect_perception_cost_for_planning=True):
    if len(trajectory.points) == 0:
        return -1

    cost_motion = trajectory.points[0].effort[0]
    if len(trajectory.points[0].effort) <= 3 or not respect_perception_cost_for_planning:  # body trajectory case
        if cost_motion < 0:
            return -1
        else:
            return cost_motion

    cost_perception = trajectory.points[0].effort[3]  # full body trajectory case
    if cost_motion < 0 or cost_perception < 0:
        return -1
    else:
        return cost_motion + cost_perception


def get_best_cost_index(costs):
    non_negative_costs = np.array(costs, copy=True)
    non_negative_costs[non_negative_costs < 0] = np.nan

    return np.nanargmin(non_negative_costs)


def is_trajectory_valid(cost):
    return cost >= 0


def get_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory: trajectory_msgs.msg.JointTrajectory):
    pan_tilt_angles = []
    for trajectory_point in full_body_trajectory.points:
        pan_tilt_angle = rmc_control_msgs.msg.PantiltCmd()
        pan_tilt_angle.pan = trajectory_point.positions[3]
        pan_tilt_angle.tilt = trajectory_point.positions[4]
        pan_tilt_angle.cmd_angle = True
        pan_tilt_angle.set_null = False

        pan_tilt_angles.append(pan_tilt_angle)

    return pan_tilt_angles


def get_path_and_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory: trajectory_msgs.msg.JointTrajectory):
    path = get_path_from_trajectory(full_body_trajectory)
    pan_tilt_angles = get_pan_tilt_angles_from_full_body_trajectory(full_body_trajectory)

    return path, pan_tilt_angles


def get_indices_of_trajectory_points(full_body_trajectory: trajectory_msgs.msg.JointTrajectory):
    return [i for i in range(0, len(full_body_trajectory.points))]


def get_index_at_end_of_trajectory(full_body_trajectory: trajectory_msgs.msg.JointTrajectory):
    return len(full_body_trajectory.points) - 1
