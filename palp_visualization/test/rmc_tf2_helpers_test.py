#!/usr/bin/env python3

from palp_visualization.helpers.rmc_tf2_helpers import *

import unittest

from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
from tf.transformations import euler_from_quaternion

from palp_visualization.helpers.msgs_helpers import get_ground_based_robot_pose


class TestRmcTf2Helpers(unittest.TestCase):

    def test_get_transfrom_source_frame_to_target_frame(self):
        pose_of_target_frame_in_source_frame = PoseStamped()
        pose_of_target_frame_in_source_frame.header.frame_id = "source"
        pose_of_target_frame_in_source_frame.header.stamp = 0.0

        pose_of_target_frame_in_source_frame.pose = get_ground_based_robot_pose(1.0, 1.0, 90)
        target_frame = "target"
        transfrom_source_frame_to_target_frame = get_transfrom_source_frame_to_target_frame(
            pose_of_target_frame_in_source_frame, target_frame)

        # We write these fields by our own, thus we test their types.
        self.assertEqual(type(TransformStamped().transform.translation),
                         type(transfrom_source_frame_to_target_frame.transform.translation))
        self.assertEqual(type(TransformStamped().transform.rotation),
                         type(transfrom_source_frame_to_target_frame.transform.rotation))

        self.assertEqual(pose_of_target_frame_in_source_frame.header.frame_id,
                         transfrom_source_frame_to_target_frame.header.frame_id)
        self.assertEqual(pose_of_target_frame_in_source_frame.header.stamp,
                         transfrom_source_frame_to_target_frame.header.stamp)
        self.assertEqual(pose_of_target_frame_in_source_frame.header.frame_id,
                         transfrom_source_frame_to_target_frame.header.frame_id)
        self.assertEqual(transfrom_source_frame_to_target_frame.child_frame_id,
                         target_frame)

        translation_pose = np.array([pose_of_target_frame_in_source_frame.pose.position.x,
                                     pose_of_target_frame_in_source_frame.pose.position.y,
                                     pose_of_target_frame_in_source_frame.pose.position.z])
        translation_transform = np.array([transfrom_source_frame_to_target_frame.transform.translation.x,
                                          transfrom_source_frame_to_target_frame.transform.translation.y,
                                          transfrom_source_frame_to_target_frame.transform.translation.z])

        self.assertAlmostEqual(np.linalg.norm(translation_pose), np.linalg.norm(translation_transform))

        euler_pose = euler_from_quaternion(np.array([pose_of_target_frame_in_source_frame.pose.orientation.x,
                                                     pose_of_target_frame_in_source_frame.pose.orientation.y,
                                                     pose_of_target_frame_in_source_frame.pose.orientation.z,
                                                     pose_of_target_frame_in_source_frame.pose.orientation.w]))
        euler_transform = euler_from_quaternion(np.array([transfrom_source_frame_to_target_frame.transform.rotation.x,
                                                          transfrom_source_frame_to_target_frame.transform.rotation.y,
                                                          transfrom_source_frame_to_target_frame.transform.rotation.z,
                                                          transfrom_source_frame_to_target_frame.transform.rotation.w]))

        self.assertAlmostEqual(euler_pose[2], -1 * euler_transform[2])


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization', 'test_rmc_tf2_helpers', TestRmcTf2Helpers)
