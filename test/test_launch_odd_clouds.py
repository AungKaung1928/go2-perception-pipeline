"""Launch test: clouds a broken or empty scan produces must not stop the node or invent points.

Two nodes, without and with level_frame. Each gets an empty cloud (valid: an empty cloud comes back),
then three unreadable ones (data cut short, no data, float64 coordinates: nothing comes back),
then a normal cloud, which must still be filtered.
Run: launch_test test/test_launch_odd_clouds.py (after sourcing the workspace).
"""
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

NODES = {'plain': '', 'level': 'base_footprint'}


def cloud(z, frame, datatype=PointField.FLOAT32, width=None, keep_bytes=None):
    dtype = np.float32 if datatype == PointField.FLOAT32 else np.float64
    data = np.array([(1.0, float(i), v) for i, v in enumerate(z)], dtype).reshape(-1, 3)
    size, width = data.itemsize, len(data) if width is None else width
    fields = [PointField(name=n, offset=i * size, datatype=datatype, count=1) for i, n in enumerate('xyz')]
    return PointCloud2(
        header=Header(frame_id=frame), height=1, width=width, fields=fields,
        point_step=3 * size, row_step=3 * size * width, data=data.tobytes()[:keep_bytes])


@pytest.mark.launch_test
def generate_test_description():
    nodes = [
        launch_ros.actions.Node(
            package='perception_pipeline', executable='ground_filter_node', name=f'filter_{name}',
            parameters=[{'level_frame': level}] if level else [],
            remappings=[('/velodyne_points', f'/{name}/in'), ('/velodyne_filtered', f'/{name}/out')],
            output='screen')
        for name, level in NODES.items()]
    static_tf = launch_ros.actions.Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'velodyne'])
    return launch.LaunchDescription([*nodes, static_tf, launch_testing.actions.ReadyToTest()])


class TestOddClouds(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def check(self, name):
        probe = rclpy.create_node(f'odd_probe_{name}')
        got = []
        probe.create_subscription(PointCloud2, f'/{name}/out', got.append, 10)
        pub = probe.create_publisher(PointCloud2, f'/{name}/in', 10)

        def until_answer(msg, seconds=20.0):
            got.clear()
            start = time.monotonic()
            while not got and time.monotonic() - start < seconds:
                pub.publish(msg)
                rclpy.spin_once(probe, timeout_sec=0.2)
            return got[0] if got else None

        try:
            # A normal cloud first: the node is up and, for 'level', the transform has arrived.
            self.assertIsNotNone(until_answer(cloud([0.0], 'velodyne')), 'no answer to a normal cloud')
            time.sleep(0.5)
            rclpy.spin_once(probe, timeout_sec=0.5)
            out = until_answer(cloud([], 'velodyne'))
            self.assertIsNotNone(out, 'no answer to an empty cloud')
            self.assertEqual(out.width, 0)
            time.sleep(0.5)
            for _ in range(10):  # answers to empty clouds still on their way
                rclpy.spin_once(probe, timeout_sec=0.05)
            for label, bad in {
                'cut short': cloud([0.0, 1.0, -1.0], 'velodyne', keep_bytes=20),
                'no data': cloud([], 'velodyne', width=2_000_000),
                'float64': cloud([0.0, 1.0, -1.0], 'velodyne', PointField.FLOAT64),
            }.items():
                self.assertIsNone(until_answer(bad, seconds=1.5), f'{label}: points came back')
            out = until_answer(cloud([0.0, -1.0, 1.0], 'velodyne'))
            self.assertIsNotNone(out, 'no answer after the unreadable clouds')
            ys = [int(p[0]) for p in point_cloud2.read_points(out, field_names=('y',))]
            self.assertEqual(ys, [0, 2])
        finally:
            probe.destroy_node()

    def test_without_level_frame(self):
        self.check('plain')

    def test_with_level_frame(self):
        self.check('level')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
