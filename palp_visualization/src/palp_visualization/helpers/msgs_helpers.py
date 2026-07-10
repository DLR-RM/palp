from geometry_msgs.msg import Point, Pose, Twist, Quaternion
from tf.transformations import quaternion_from_euler


def get_zero_pose():
    return get_pose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def get_ground_based_robot_pose(x, y, yaw):
    return get_pose(x, y, 0.0, 0.0, 0.0, yaw)


def get_pose(x, y, z, roll, pitch, yaw):
    # quaternion_from_euler returns a numpy array that we need to unpack for Quaternion's init. grrrr
    return Pose(position=Point(x, y, z), orientation=Quaternion(*quaternion_from_euler(roll, pitch, yaw)))


def get_zero_twist():
    return Twist(linear=[0.0, 0.0, 0.0], angular=[0.0, 0.0, 0.0])


def get_ground_based_robot_twist(vel_linear_x, vel_linear_y, vel_angular_z):
    return Twist(linear=[vel_linear_x, vel_linear_y, 0.0], angular=[0.0, 0.0, vel_angular_z])


def get_in_place_rotation_twist(vel_angular_z):
    return get_ground_based_robot_twist(0.0, 0.0, vel_angular_z)


def get_carlike_twist(vel_linear_x, vel_angular_z):
    return get_ground_based_robot_twist(vel_linear_x, 0.0, vel_angular_z)
