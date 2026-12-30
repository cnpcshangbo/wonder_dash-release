"""Kill the driver while the robot drives. It has to come back without driving on."""
import os
import signal
import time
import unittest

from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy

PIDS = []       # of every process that was started as driver of the robot 'dash'


def remember(event, _context):
    if 'dash_driver' in event.process_name and '__ns:=/dash' in event.cmd:
        PIDS.append(event.pid)


def robot(namespace):
    launch_file = PathJoinSubstitution(
        [FindPackageShare('wonder_dash_bringup'), 'launch', 'dash.launch.py'])
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={'backend': 'fake', 'namespace': namespace}.items())


def generate_test_description():
    return LaunchDescription([
        RegisterEventHandler(OnProcessStart(on_start=remember)),
        # After the group its arguments are gone, and the second robot brings its own. A
        # restarted driver still has to belong to the robot that lost one.
        GroupAction([robot('dash')]),
        robot('other'),
        ReadyToTest(),
    ])


class TestCrash(unittest.TestCase):

    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('crash_test')
        self.speeds = []
        self.node.create_subscription(
            Odometry, '/dash/odom', lambda m: self.speeds.append(m.twist.twist.linear.x), 10)
        self.cmd_vel = self.node.create_publisher(Twist, '/dash/cmd_vel', 10)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def drive_until(self, condition, what, timeout=15.0, speed=0.15):
        message = Twist()
        message.linear.x = speed
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end, f'timed out waiting for {what}')
            self.cmd_vel.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def drive_for(self, seconds, speed=0.15):
        end = time.monotonic() + seconds
        self.drive_until(lambda: time.monotonic() > end, 'the time to pass', speed=speed)

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_the_driver_returns_but_does_not_drive_on(self):
        self.drive_until(lambda: self.speeds, 'the first driver')
        self.wait(4.0)
        self.drive_until(lambda: self.speeds[-1] > 0.1, 'the robot to drive')
        # On a busy computer a new driver may hear a program that publishes all along only
        # after settle_time. The second round does the same by starting late.
        for late in (0.0, 4.0):
            with self.subTest(late=late):
                self.crash_and_return(late)

    def crash_and_return(self, late):
        drivers = len(PIDS)
        os.kill(PIDS[-1], signal.SIGKILL)
        self.wait(0.5)
        self.speeds.clear()
        if late:
            end = time.monotonic() + 15.0
            while not self.speeds and time.monotonic() < end:
                self.wait(0.1)
            self.wait(late)
        self.drive_until(lambda: self.speeds, 'the next driver')
        self.assertEqual(len(PIDS), drivers + 1)
        self.drive_for(5.0)         # past settle_time, with commands all along
        self.assertEqual(set(self.speeds), {0.0})
        # Silence isn't enough: after a crash, commands can fail to arrive for a while.
        self.wait(2.5)
        self.drive_for(1.0)
        self.assertEqual(set(self.speeds), {0.0})
        self.drive_for(1.0, speed=0.0)
        self.drive_until(lambda: self.speeds[-1] > 0.1, 'the robot to drive again')
