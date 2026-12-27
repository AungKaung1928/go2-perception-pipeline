"""Launch test for the level_frame parameter.

The sensor sits 0.343 m above a flat floor and is pitched 2 deg. Without the parameter the node keeps
floor points and loses a low obstacle; with it, exactly the obstacles come back. A transform that arrives
after its cloud is waited for; without any transform the cloud is dropped with a warning.
Run: launch_test test/test_launch_level.py (after sourcing the workspace).
"""
import math
import time
import unittest

from geometry_msgs.msg import TransformStamped
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

PITCH, HEIGHT = math.radians(2.0), 0.343
FLOOR = [(x, 0.0) for x in (-6.0, -2.0, 0.5, 2.0, 4.0, 8.0)]  # forward distance, height above the floor
OBSTACLES = [(3.0, 0.1), (2.0, 0.5), (-3.0, 0.1), (-2.0, 0.5), (3.0, 1.0)]
# Node name: its level_frame, and the frame of the clouds it gets.
NODES = {
    'plain': ('', 'velodyne'),
    'level': ('base_footprint', 'velodyne'),
    'late': ('base_footprint', 'late_velodyne'),  # its transform is sent after each cloud
    'missing': ('no_such_frame', 'velodyne'),
}


def in_sensor(x, height):
    """Forward distance and height above the floor to sensor-frame x and z."""
    z, c, s = height - HEIGHT, math.cos(PITCH), math.sin(PITCH)
    return c * x - s * z, s * x + c * z


# y is the point's number, so that every returned point can be recognised.
POINTS = [(px, float(i), pz) for i, (px, pz) in enumerate(in_sensor(*p) for p in FLOOR + OBSTACLES)]
KEPT_PLAIN = [i for i, p in enumerate(POINTS) if -0.3 <= p[2] <= 5.0]
KEPT_LEVEL = list(range(len(FLOOR), len(POINTS)))


@pytest.mark.launch_test
def generate_test_description():
    nodes = {
        name: launch_ros.actions.Node(
            package='perception_pipeline', executable='ground_filter_node', name=f'filter_{name}',
            parameters=[{'level_frame': level}] if level else [],
            remappings=[('/velodyne_points', f'/{name}/in'), ('/velodyne_filtered', f'/{name}/out')],
            output='screen')
        for name, (level, _) in NODES.items()}
    static_tf = launch_ros.actions.Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--z', str(HEIGHT), '--pitch', str(PITCH),
                   '--frame-id', 'base_footprint', '--child-frame-id', 'velodyne'])
    actions = [*nodes.values(), static_tf, launch_testing.actions.ReadyToTest()]
    return launch.LaunchDescription(actions), {'missing_node': nodes['missing']}


class TestLevelFrame(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.probe = rclpy.create_node('level_probe')
        self.tf_pub = self.probe.create_publisher(TFMessage, '/tf', 10)

    def tearDown(self):
        self.probe.destroy_node()

    def run_clouds(self, name, seconds=20.0):
        """Send clouds until one comes back. Returns it with the stamps sent, or None after the time limit."""
        frame, got, stamps = NODES[name][1], [], []
        sub = self.probe.create_subscription(PointCloud2, f'/{name}/out', got.append, 10)
        pub = self.probe.create_publisher(PointCloud2, f'/{name}/in', 10)
        start = time.monotonic()
        while not got and time.monotonic() - start < seconds:
            stamp = self.probe.get_clock().now().to_msg()
            stamps.append(stamp)
            header = Header(frame_id=frame, stamp=stamp)
            pub.publish(point_cloud2.create_cloud_xyz32(header, [*POINTS, (1.0, 99.0, float('nan'))]))
            if name == 'late':
                time.sleep(0.015)
                tf = TransformStamped(header=Header(frame_id='base_footprint', stamp=stamp), child_frame_id=frame)
                tf.transform.translation.z = HEIGHT
                tf.transform.rotation.y, tf.transform.rotation.w = math.sin(PITCH / 2), math.cos(PITCH / 2)
                self.tf_pub.publish(TFMessage(transforms=[tf]))
            rclpy.spin_once(self.probe, timeout_sec=0.2)
        self.probe.destroy_subscription(sub)
        self.probe.destroy_publisher(pub)
        return (got[0] if got else None), stamps

    def check(self, name, expected):
        out, stamps = self.run_clouds(name)
        self.assertIsNotNone(out, f'nothing on /{name}/out within 20 s')
        self.assertEqual(out.header.frame_id, NODES[name][1])
        self.assertIn(out.header.stamp, stamps)
        points = [tuple(float(v) for v in p) for p in point_cloud2.read_points(out, field_names=('x', 'y', 'z'))]
        self.assertEqual([int(p[1]) for p in points], expected)
        for p in points:  # the original sensor-frame points, not the levelled ones
            for a, b in zip(p, POINTS[int(p[1])]):
                self.assertAlmostEqual(a, b, places=6)

    def test_plain_keeps_floor_and_loses_an_obstacle(self):
        self.assertEqual(KEPT_PLAIN, [3, 4, 5, 6, 7, 9, 10])  # floor 3-5 kept, obstacle 8 lost
        self.check('plain', KEPT_PLAIN)

    def test_level_returns_exactly_the_obstacles(self):
        self.check('level', KEPT_LEVEL)

    def test_late_transform_is_waited_for(self):
        self.check('late', KEPT_LEVEL)

    def test_level_frame_is_refused_while_running(self):
        # It is read once at startup. Accepting a change would show a frame that the node does not use.
        client = self.probe.create_client(SetParameters, '/filter_plain/set_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=20.0))
        new = Parameter('level_frame', value='base_footprint').to_parameter_msg()
        future = client.call_async(SetParameters.Request(parameters=[new]))
        rclpy.spin_until_future_complete(self.probe, future, timeout_sec=10.0)
        self.assertFalse(future.result().results[0].successful)

    def test_missing_transform_drops_the_cloud(self, proc_output, missing_node):
        out, _ = self.run_clouds('missing', seconds=3.0)
        self.assertIsNone(out)
        proc_output.assertWaitFor('Cloud dropped, no tf', process=missing_node, timeout=5)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
