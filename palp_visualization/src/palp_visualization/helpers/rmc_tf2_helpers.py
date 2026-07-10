from typing import Tuple

from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Transform, TransformStamped, Vector3
import numpy as np
# tf.transformations works purely on numpy arrays and is therefore _compatible_ with tf2
from tf import transformations as t
import tf2_geometry_msgs

from palp_visualization.helpers.msgs_helpers import get_zero_pose


def get_transform_stamped(trans, rot, target_frame, source_frame, lookup_time):
    transform_stamped_source_frame_to_target_frame = TransformStamped()
    transform_stamped_source_frame_to_target_frame.header.stamp = lookup_time
    transform_stamped_source_frame_to_target_frame.header.frame_id = target_frame
    transform_stamped_source_frame_to_target_frame.child_frame_id = source_frame
    transform_stamped_source_frame_to_target_frame.transform.translation.x = trans[0]
    transform_stamped_source_frame_to_target_frame.transform.translation.y = trans[1]
    transform_stamped_source_frame_to_target_frame.transform.translation.z = trans[2]
    transform_stamped_source_frame_to_target_frame.transform.rotation.x = rot[0]
    transform_stamped_source_frame_to_target_frame.transform.rotation.y = rot[1]
    transform_stamped_source_frame_to_target_frame.transform.rotation.z = rot[2]
    transform_stamped_source_frame_to_target_frame.transform.rotation.w = rot[3]

    return transform_stamped_source_frame_to_target_frame


def get_translation_and_rotation_as_numpy_array_from_pose(pose: Pose) -> Tuple[np.ndarray, np.ndarray]:
    translation = np.array([pose.position.x,
                            pose.position.y,
                            pose.position.z])

    rotation = np.array([pose.orientation.x,
                         pose.orientation.y,
                         pose.orientation.z,
                         pose.orientation.w])

    return translation, rotation


def get_translation_and_rotation_as_numpy_array_from_transform(transform: Transform) -> Tuple[np.ndarray, np.ndarray]:
    translation = np.array([transform.translation.x,
                            transform.translation.y,
                            transform.translation.z])

    rotation = np.array([transform.rotation.x,
                         transform.rotation.y,
                         transform.rotation.z,
                         transform.rotation.w])

    return translation, rotation


def get_inverse_from_transform(transform: Transform) -> Transform:
    translation, rotation = \
        get_translation_and_rotation_as_numpy_array_from_transform(transform)
    transform_matrix = t.concatenate_matrices(t.translation_matrix(translation), t.quaternion_matrix(rotation))

    inversed_transform_matrix = t.inverse_matrix(transform_matrix)
    inversed_translation = t.translation_from_matrix(inversed_transform_matrix)
    inversed_rotation = t.quaternion_from_matrix(inversed_transform_matrix)

    return Transform(translation=Vector3(*inversed_translation), rotation=Quaternion(*inversed_rotation))


def get_inverse_of_transform_stamped(transform_source_frame_to_target_frame: TransformStamped) -> TransformStamped:
    transform_target_frame_to_source_frame = TransformStamped()

    transform_target_frame_to_source_frame.header.frame_id = \
        transform_source_frame_to_target_frame.child_frame_id
    transform_target_frame_to_source_frame.header.stamp = transform_source_frame_to_target_frame.header.stamp
    transform_target_frame_to_source_frame.child_frame_id = transform_source_frame_to_target_frame.header.frame_id

    transform_target_frame_to_source_frame.transform = \
        get_inverse_from_transform(transform_source_frame_to_target_frame.transform)

    return transform_target_frame_to_source_frame


def get_transfrom_source_frame_to_target_frame(pose_stamped_of_target_frame_in_source_frame: PoseStamped,
                                               target_frame: str) -> TransformStamped:
    transform_source_frame_to_target_frame = TransformStamped()

    transform_source_frame_to_target_frame.header.frame_id = \
        pose_stamped_of_target_frame_in_source_frame.header.frame_id
    transform_source_frame_to_target_frame.header.stamp = pose_stamped_of_target_frame_in_source_frame.header.stamp
    transform_source_frame_to_target_frame.child_frame_id = target_frame

    translation, rotation = \
        get_translation_and_rotation_as_numpy_array_from_pose(pose_stamped_of_target_frame_in_source_frame.pose)
    transform_matrix = t.concatenate_matrices(t.translation_matrix(translation), t.quaternion_matrix(rotation))

    inversed_transform_matrix = t.inverse_matrix(transform_matrix)
    inversed_translation = t.translation_from_matrix(inversed_transform_matrix)
    inversed_rotation = t.quaternion_from_matrix(inversed_transform_matrix)

    transform_source_frame_to_target_frame.transform = Transform(translation=Vector3(*inversed_translation),
                                                                 rotation=Quaternion(*inversed_rotation))

    return transform_source_frame_to_target_frame


def get_pose_of_target_frame_in_source_frame(
        transform_stamped_source_frame_to_target_frame: TransformStamped) -> PoseStamped:
    transform_stamped_target_frame_to_source_frame = \
        get_inverse_of_transform_stamped(transform_stamped_source_frame_to_target_frame)

    origin_target_frame_in_target_frame = PoseStamped()
    origin_target_frame_in_target_frame.header.frame_id = transform_stamped_source_frame_to_target_frame.child_frame_id
    origin_target_frame_in_target_frame.header.stamp = transform_stamped_source_frame_to_target_frame.header.stamp
    origin_target_frame_in_target_frame.pose = get_zero_pose()

    pose_target_frame_in_source_pose = \
        tf2_geometry_msgs.do_transform_pose(origin_target_frame_in_target_frame,
                                            transform_stamped_target_frame_to_source_frame)

    return pose_target_frame_in_source_pose


def concatenate_transform(transform_frame_1_to_frame_2: TransformStamped,
                          transform_frame_0_to_frame_1: TransformStamped) -> TransformStamped:
    translation_frame_1_to_frame_2, rotation_frame_1_to_frame_2 = \
        get_translation_and_rotation_as_numpy_array_from_transform(transform_frame_1_to_frame_2)
    transform_matrix_frame_1_to_frame_2 =\
        t.concatenate_matrices(t.translation_matrix(translation_frame_1_to_frame_2),
                               t.quaternion_matrix(rotation_frame_1_to_frame_2))

    translation_frame_0_to_frame_1, rotation_frame_0_to_frame_1 =\
        get_translation_and_rotation_as_numpy_array_from_transform(transform_frame_0_to_frame_1)
    transform_matrix_frame_0_to_frame_1 =\
        t.concatenate_matrices(t.translation_matrix(translation_frame_0_to_frame_1),
                               t.quaternion_matrix(rotation_frame_0_to_frame_1))

    transform_matrix_frame_0_to_frame_2 =\
        t.concatenate_matrices(transform_matrix_frame_0_to_frame_1,
                               transform_matrix_frame_1_to_frame_2)

    translation = t.translation_from_matrix(transform_matrix_frame_0_to_frame_2)
    rotation = t.quaternion_from_matrix(transform_matrix_frame_0_to_frame_2)

    transform_frame_0_to_frame_2 = TransformStamped()
    transform_frame_0_to_frame_2.transform = Transform(translation=Vector3(*translation),
                                                       rotation=Quaternion(*rotation))

    # we pick the older stamp as this transform is only as accurate in time as the oldest transform
    transform_matrix_frame_0_to_frame_2.header.stamp =\
        transform_matrix_frame_1_to_frame_2.header.stamp if\
        transform_matrix_frame_1_to_frame_2.header.stamp < transform_matrix_frame_0_to_frame_1.header.stamp\
        else transform_matrix_frame_0_to_frame_1.header.stamp

    transform_matrix_frame_0_to_frame_2.header.child_frame_id = \
        transform_matrix_frame_1_to_frame_2.child_frame_id

    transform_matrix_frame_0_to_frame_2.header.frame_id =\
        transform_matrix_frame_0_to_frame_1.header.frame_id

    return transform_frame_0_to_frame_2
