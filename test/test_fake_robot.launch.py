"""Start the real launch file with a simulated robot and use it over ROS."""
import math
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, Joy, Range
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener
from wonder_dash_msgs.action import DriveDistance, Turn
from wonder_dash_msgs.srv import PlaySound, SetLight


def generate_test_description():
    launch_file = PathJoinSubstitution(
        [FindPackageShare('wonder_dash_bringup'), 'launch', 'dash.launch.py'])
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file),
                                 launch_arguments={'backend': 'fake'}.items()),
        ReadyToTest(),
    ])


class TestFakeRobot(unittest.TestCase):

    settled = False

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('fake_robot_test')
        cls.latest, cls.count = {}, {}

        def listen(kind, topic, qos=10):
            def store(message):
                cls.latest[topic] = message
                cls.count[topic] = cls.count.get(topic, 0) + 1
            node.create_subscription(kind, topic, store, qos)

        listen(Odometry, '/dash/odom')
        listen(Joy, '/dash/buttons')
        listen(JointState, '/dash/joint_states')
        listen(DiagnosticArray, '/diagnostics')
        listen(Imu, '/dash/imu', qos_profile_sensor_data)
        for name in ('front_left', 'front_right', 'rear'):
            listen(Range, f'/dash/range/{name}', qos_profile_sensor_data)
        cls.cmd_vel = node.create_publisher(Twist, '/dash/cmd_vel', 10)
        cls.tf = Buffer()
        cls.listener = TransformListener(cls.tf, node)
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join(5.0)
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.wait(lambda: '/dash/odom' in self.latest, 'odometry')
        if not self.settled:        # the driver refuses to move right after connecting
            self.wait(self.healthy, 'a healthy status')
            type(self).settled = True
        self.assertTrue(self.call(SetBool, 'e_stop', data=False).success)
        self.assertTrue(self.call(Trigger, 'reset_pose').success)

    # --- helpers ---

    def wait(self, condition, what, timeout=15.0):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end, f'timed out waiting for {what}')
            time.sleep(0.01)

    def healthy(self):
        message = self.latest.get('/diagnostics')
        return message and message.status[0].level == DiagnosticStatus.OK

    def result_of(self, future, what, timeout=15.0):
        self.wait(future.done, what, timeout)
        return future.result()

    def call(self, kind, name, **fields):
        client = self.node.create_client(kind, f'/dash/{name}')
        self.assertTrue(client.wait_for_service(10.0), f'no service {name}')
        return self.result_of(client.call_async(kind.Request(**fields)), name)

    def send_goal(self, kind, name, feedback=None, **fields):
        client = ActionClient(self.node, kind, f'/dash/{name}')
        self.assertTrue(client.wait_for_server(10.0), f'no action {name}')
        handle = self.result_of(client.send_goal_async(
            kind.Goal(**fields), feedback_callback=feedback), name)
        self.assertTrue(handle.accepted)
        return handle

    def finish(self, handle):
        response = self.result_of(handle.get_result_async(), 'the action result', 30.0)
        return response.status, response.result

    def drive(self, linear, angular, seconds):
        message = Twist()
        message.linear.x, message.angular.z = linear, angular
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd_vel.publish(message)
            time.sleep(0.05)

    @property
    def x(self):
        return self.latest['/dash/odom'].pose.pose.position.x

    @property
    def speed(self):
        return self.latest['/dash/odom'].twist.twist.linear.x

    # --- tests ---

    def test_every_sensor_topic_streams(self):
        topics = ['odom', 'imu', 'buttons', 'joint_states',
                  'range/front_left', 'range/front_right', 'range/rear']
        self.wait(lambda: all(f'/dash/{t}' in self.latest for t in topics), 'all topics')
        before = dict(self.count)
        time.sleep(2.0)
        for topic in topics:
            rate = (self.count[f'/dash/{topic}'] - before[f'/dash/{topic}']) / 2.0
            self.assertGreater(rate, 20.0, topic)       # the fake sends 25 Hz
            self.assertLess(rate, 40.0, topic)
        imu = self.latest['/dash/imu']
        self.assertAlmostEqual(imu.linear_acceleration.z, 9.81, delta=0.05)
        self.assertEqual(imu.orientation_covariance[0], -1.0)
        self.assertTrue(math.isinf(self.latest['/dash/range/rear'].range))

    def test_stamps_are_current(self):
        stamp = Time.from_msg(self.latest['/dash/odom'].header.stamp)
        age = (self.node.get_clock().now() - stamp).nanoseconds * 1e-9
        self.assertLess(abs(age), 0.5)

    def test_diagnostics_report_a_healthy_robot(self):
        self.wait(self.healthy, 'a healthy status')
        status = self.latest['/diagnostics'].status[0]
        self.assertEqual(status.name, 'dash/dash_driver: robot')
        values = {v.key: v.value for v in status.values}
        self.assertEqual((values['backend'], values['picked_up']), ('fake', 'False'))

    def test_transforms_connect_odometry_to_the_sensors(self):
        for frame in ('imu_link', 'range_rear_link', 'left_wheel_link', 'head_link'):
            self.wait(lambda: self.tf.can_transform('odom', frame, Time()), frame)

    def test_cmd_vel_drives_and_the_watchdog_stops(self):
        self.drive(0.15, 0.0, 1.5)
        self.assertGreater(self.x, 0.1)
        self.wait(lambda: self.speed == 0.0, 'the watchdog', 2.0)
        x = self.x
        time.sleep(0.5)
        self.assertAlmostEqual(self.x, x, delta=0.001)

    def test_actions_reach_the_target_and_report_progress(self):
        progress = []
        handle = self.send_goal(
            DriveDistance, 'drive_distance', distance=-0.2, max_speed=0.15,
            feedback=lambda m: progress.append(m.feedback.distance_travelled))
        status, result = self.finish(handle)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertTrue(result.success)
        self.assertAlmostEqual(result.distance_travelled, -0.2, delta=0.02)
        self.assertGreater(len(progress), 3)

        status, result = self.finish(self.send_goal(Turn, 'turn', angle=math.pi / 2))
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertAlmostEqual(result.angle_turned, math.pi / 2, delta=0.1)
        self.assertGreater(self.latest['/dash/odom'].pose.pose.orientation.z, 0.6)

    def test_a_goal_can_be_canceled_and_only_one_runs(self):
        handle = self.send_goal(DriveDistance, 'drive_distance', distance=2.0)
        status, result = self.finish(self.send_goal(Turn, 'turn', angle=1.0))
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('another motion', result.message)
        self.result_of(handle.cancel_goal_async(), 'the cancel response')
        status, result = self.finish(handle)
        self.assertEqual(status, GoalStatus.STATUS_CANCELED)
        self.assertFalse(result.success)
        self.wait(lambda: self.speed == 0.0, 'the robot to stop', 2.0)

    def test_cmd_vel_takes_over_from_a_goal(self):
        handle = self.send_goal(DriveDistance, 'drive_distance', distance=2.0)
        time.sleep(0.5)
        self.cmd_vel.publish(Twist())
        status, result = self.finish(handle)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('cmd_vel', result.message)

    def test_emergency_stop_latches(self):
        self.drive(0.15, 0.0, 0.5)
        self.assertTrue(self.call(SetBool, 'e_stop', data=True).success)
        self.drive(0.15, 0.0, 1.0)
        self.assertEqual(self.speed, 0.0)
        status, result = self.finish(self.send_goal(Turn, 'turn', angle=1.0))
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('emergency stop', result.message)
        self.drive(0.15, 0.0, 0.2)
        self.call(SetBool, 'e_stop', data=False)
        self.drive(0.15, 0.0, 1.0)          # still the same stream of commands
        self.assertEqual(self.speed, 0.0)
        self.wait(self.healthy, 'the driver to notice the pause')
        self.drive(0.15, 0.0, 0.7)
        self.assertGreater(self.speed, 0.05)

    def test_lights_and_sounds(self):
        request = SetLight.Request(light='neck')
        request.color.r = 1.0
        self.assertTrue(self.call(SetLight, 'set_light', color=request.color,
                                  light='neck').success)
        self.assertTrue(self.call(SetLight, 'set_light', color=request.color).success)
        response = self.call(SetLight, 'set_light', light='nose')
        self.assertFalse(response.success)
        self.assertIn('neck', response.message)
        self.assertTrue(self.call(PlaySound, 'play_sound', sound='hi').success)
        self.assertTrue(self.call(PlaySound, 'play_sound').success)
        self.assertFalse(self.call(PlaySound, 'play_sound', sound='nope').success)

    def test_zz_leave_a_goal_running_for_the_shutdown_test(self):
        self.send_goal(DriveDistance, 'drive_distance', distance=5.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_clean_exit(self, proc_info, proc_output):
        launch_testing.asserts.assertExitCodes(proc_info)
        text = ''.join(o.text.decode() for o in proc_output)
        self.assertNotIn('Traceback', text)
