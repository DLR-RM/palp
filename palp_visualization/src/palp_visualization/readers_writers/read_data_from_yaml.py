import math
import re
from typing import List

import numpy as np
import yaml

import geometry_msgs
from geometry_msgs.msg import Point


def read_dict_from_yamlfile(yaml_filename):
    with open(yaml_filename, "r") as stream:
        try:
            data = yaml.load(stream, Loader=yaml.CLoader)
        except yaml.YAMLError as exc:
            print(exc)

    return data


def read_points_from_yaml(yaml_filename, key: str):
    points_as_string = read_dict_from_yamlfile(yaml_filename)[key]
    points_only_numbers = re.findall(r"[-+]?(?:\d*\.\d+|\d+)", points_as_string)

    points = []
    for i in range(0, math.floor(len(points_only_numbers) / 2)):
        x = float(points_only_numbers[i * 2])
        y = float(points_only_numbers[i * 2 + 1])
        p = Point(x, y, 0.0)
        points.append(p)

    return points


def read_body_footprint_as_points_from_yaml(yaml_filename):
    return read_points_from_yaml(yaml_filename, "footprint")


def read_pan_tilt_footprint_as_points_from_yaml(yaml_filename):
    return read_points_from_yaml(yaml_filename, "pan_tilt_footprint")


def read_frustrum_as_points_from_yaml(yaml_filename):
    return read_points_from_yaml(yaml_filename, "frustrum")


def points_as_numpy_array(points: List[geometry_msgs.msg.Point]):
    x = []
    y = []
    for foot in points:
        x.append(foot.x)
        y.append(foot.y)

    return np.array([x, y]).transpose()


def read_trajectories_costs_as_numpy_array_from_yaml(yaml_fileame):
    data_as_dict = read_dict_from_yamlfile(yaml_fileame)
    data_as_numpy_array = np.empty(shape=(len(data_as_dict), ), dtype=np.float)
    for key in data_as_dict:
        data_as_numpy_array[key] = data_as_dict[key]

    return data_as_numpy_array
