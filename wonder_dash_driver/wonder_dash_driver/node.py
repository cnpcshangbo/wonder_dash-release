"""ROS 2 node for the Wonder Workshop Dash robot. Unofficial."""
from __future__ import annotations

from dataclasses import fields, replace
import math
from pathlib import Path
import signal
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, Joy, Range
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from wonder_dash_msgs.action import DriveDistance, Turn
from wonder_dash_msgs.srv import PlaySound, SetLight

from . import protocol
from .core import DashCore, DriverConfig, MotionRejected, MotionState
from .fake import FakeDash
from .link import EventKind

POLL_PERIOD = 0.02      # s
RANGE_NAMES = ('front_left', 'front_right', 'rear')

# Rough guesses, to be replaced with measurements (docs/hardware_checklist.md).
RANGE_FOV = 0.5         # rad
ODOM_VARIANCE = (0.001, 0.001, 0.003)   # x, y, yaw
UNKNOWN_VARIANCE = 1e6                  # axes a planar robot does not measure
GYRO_VARIANCE = 0.001
ACCEL_VARIANCE = 0.05

PARAMETER_HELP = {
    'max_linear': 'Speed limit in m/s, also the default speed of drive_distance.',
    'max_angular': 'Turn rate limit in rad/s, also the default speed of turn.',
    'cmd_timeout': 'Stop when cmd_vel has been silent for this many seconds.',
    'pause_time': 'After an interruption, follow cmd_vel again once it has been silent for this '
                  'many seconds or has sent zero.',
    'sensor_timeout': 'Abort a motion when wheel data is older than this, in seconds.',
    'settle_time': 'Refuse to move for this many seconds after connecting.',
    'wait_for_zero': 'Follow cmd_vel only after it has sent zero once. Always so when the '
                     'launch file starts a crashed driver again.',
    'coast_time': 'Actions stop this many seconds of travel before the target. Raise it if '
                  'they go too far.',
    'stop_when_lifted': 'Refuse to move while the robot reports being picked up.',
    'drive_encoding': "'packed' (command 0x02) or 'lin_ang' (command 0x25).",
    'packed_linear_lsb': 'm/s per count of the packed encoding. Roughly calibrated.',
    'packed_angular_lsb': 'rad/s per count of the packed encoding. Roughly calibrated.',
    'angular_sign': 'Set to -1 if positive angular.z turns the robot clockwise.',
    'left_tick_sign': 'Set to -1 if the left encoder counts down when driving forward.',
    'right_tick_sign': 'Set to -1 if the right encoder counts down when driving forward.',
    'heading_source': "'robot' (its own heading estimate) or 'wheels'.",
}


def _seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def _diagonal(size, values):
    matrix = [0.0] * (size * size)
    for i, value in enumerate(values):
        matrix[i * (size + 1)] = float(value)
    return matrix


class DashNode(Node):
    """Connects one robot, real or simulated, to ROS topics, services and actions."""

    def __init__(self):
        super().__init__('dash_driver')
        self._lock = threading.RLock()      # guards the core and the link
        self._read_parameters()
        self.link = self._make_link()
        self.core = DashCore(self.link, self._config)
        self._detail = None
        self._packets = 0
        self._packets_since = time.monotonic()
        self._slowest_write = 0.0       # s, since the last diagnostics message

        self._odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self._imu_pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self._range_pubs = [
            self.create_publisher(Range, f'range/{name}', qos_profile_sensor_data)
            for name in RANGE_NAMES]
        self._buttons_pub = self.create_publisher(Joy, 'buttons', 10)
        self._joints_pub = self.create_publisher(JointState, 'joint_states', 10)
        self._diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self._tf = TransformBroadcaster(self) if self._publish_tf else None

        if self._stamped:
            self.create_subscription(
                TwistStamped, 'cmd_vel', lambda m: self._on_cmd_vel(m.twist), 10)
        else:
            self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)

        self.create_service(Trigger, 'reset_pose', self._on_reset_pose)
        self.create_service(SetBool, 'e_stop', self._on_estop)
        self.create_service(SetLight, 'set_light', self._on_light)
        self.create_service(PlaySound, 'play_sound', self._on_sound)

        # Goals block a thread while they run, so they get their own group.
        goals = ReentrantCallbackGroup()
        self._make_action(DriveDistance, 'drive_distance', 'linear', 'distance',
                          'distance_travelled', goals)
        self._make_action(Turn, 'turn', 'angular', 'angle', 'angle_turned', goals)

        self.create_timer(POLL_PERIOD, self._on_poll)
        self.create_timer(1.0, self._on_diagnostics)
        self.link.start()

    # --- setup ---

    def _parameter(self, name, default, text):
        descriptor = ParameterDescriptor(description=text, read_only=True)
        return self.declare_parameter(name, default, descriptor).value

    def _read_parameters(self):
        self._backend = self._parameter(
            'backend', 'ble', "'ble' for a real robot, 'fake' for a simulated one.")
        self._address = self._parameter(
            'address', '', 'Bluetooth address. Empty connects to the first Dash found.')
        self._odom_frame = self._parameter('odom_frame', 'odom', 'Odometry frame.')
        self._base_frame = self._parameter('base_frame', 'base_link', 'Robot frame.')
        self._prefix = self._parameter(
            'frame_prefix', '', 'Prepended to every frame name, for several robots.')
        self._publish_tf = self._parameter(
            'publish_tf', True, 'Broadcast odom to base_link. Turn off when fusing.')
        self._stamped = self._parameter(
            'stamped_cmd_vel', False, 'Subscribe to TwistStamped instead of Twist.')
        self._config = DriverConfig(**{
            f.name: self._parameter(f.name, f.default, PARAMETER_HELP.get(
                f.name, 'See doc/protocol.md.')) for f in fields(DriverConfig)})
        restart_file = self._parameter(
            'restart_file', '', 'Set by the launch file to a new name. If the file exists, '
            'this driver is a restarted one, and wait_for_zero applies.')
        if restart_file and self._restarted(Path(restart_file)):
            self.get_logger().warning('started again: cmd_vel has to send zero first')
            self._config = replace(self._config, wait_for_zero=True)

    def _restarted(self, file):
        """Whether an earlier driver made this file. Make it if not."""
        try:
            file.touch(exist_ok=False)
        except FileExistsError:
            return True
        except OSError as error:
            self.get_logger().warning(f'cannot tell whether this is a restart: {error}')
            return True
        return False

    def _make_link(self):
        if self._backend == 'fake':
            cfg = self._config
            return FakeDash(packed_linear_lsb=cfg.packed_linear_lsb,
                            packed_angular_lsb=cfg.packed_angular_lsb,
                            angular_sign=cfg.angular_sign,
                            left_tick_sign=cfg.left_tick_sign)
        if self._backend == 'ble':
            from .ble import BleLink     # bleak is only needed here
            return BleLink(self._address)
        raise ValueError(f"backend must be 'ble' or 'fake', got {self._backend!r}")

    def _frame(self, name):
        return self._prefix + name

    # --- commands ---

    def _on_cmd_vel(self, twist):
        with self._lock:
            try:
                reason = self.core.command_velocity(
                    twist.linear.x, twist.angular.z, time.monotonic())
            except protocol.ProtocolError as error:
                self.get_logger().error(str(error), throttle_duration_sec=2.0)
                return
        if reason and (twist.linear.x or twist.angular.z):
            self.get_logger().warning(f'ignoring cmd_vel: {reason}', throttle_duration_sec=5.0)

    def _on_reset_pose(self, _request, response):
        with self._lock:
            self.core.reset_pose()
        response.success, response.message = True, 'odometry is back at the origin'
        return response

    def _on_estop(self, request, response):
        with self._lock:
            self.core.set_estop(request.data)
        response.success = True
        response.message = 'stopped; call again with false to release' if request.data \
            else 'released; cmd_vel is followed again after a pause'
        self.get_logger().warning(f'emergency stop: {response.message}')
        return response

    def _on_light(self, request, response):
        color = request.color
        names = [request.light] if request.light else protocol.LIGHT_NAMES
        return self._send(response, lambda: [
            protocol.encode_light(name, color.r, color.g, color.b) for name in names])

    def _on_sound(self, request, response):
        return self._send(response, lambda: [protocol.encode_sound(request.sound)])

    def _send(self, response, encode):
        try:
            packets = encode()
        except protocol.ProtocolError as error:
            response.success, response.message = False, str(error)
            return response
        with self._lock:
            response.success = self.link.connected
            response.message = '' if self.link.connected else 'robot is not connected'
            for packet in packets:
                self.link.send(packet)
        return response

    # --- actions ---

    def _make_action(self, action, name, axis, target_field, progress_field, group):
        def execute(handle):
            return self._run_goal(handle, action, axis, target_field, progress_field)

        ActionServer(self, action, name, execute, callback_group=group,
                     goal_callback=lambda _goal: GoalResponse.ACCEPT,
                     cancel_callback=lambda _handle: CancelResponse.ACCEPT)

    def _run_goal(self, handle, action, axis, target_field, progress_field):
        goal, result = handle.request, action.Result()
        try:
            with self._lock:
                motion = self.core.start_motion(
                    axis, getattr(goal, target_field), goal.max_speed,
                    _seconds(goal.time_allowance), time.monotonic())
        except MotionRejected as error:
            result.message = str(error)
            handle.abort()
            return result
        while not motion.finished.wait(0.1) and rclpy.ok():
            if handle.is_cancel_requested:
                with self._lock:
                    if self.core.motion is motion:
                        self.core.cancel_motion('canceled by the client')
            feedback = action.Feedback()
            setattr(feedback, progress_field, motion.progress)
            handle.publish_feedback(feedback)
        setattr(result, progress_field, motion.progress)
        result.success = motion.state is MotionState.SUCCEEDED
        result.message = motion.reason
        if result.success:
            handle.succeed()
        elif motion.state is MotionState.CANCELED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return result

    # --- robot to ROS ---

    def _on_poll(self):
        with self._lock:
            # Packets carry monotonic arrival times; shift them to the ROS clock.
            ros_now, mono_now = self.get_clock().now(), time.monotonic()
            for event in self.link.poll(mono_now):
                packet = self.core.handle(event)
                stamp = (ros_now - Duration(seconds=mono_now - event.stamp)).to_msg()
                if event.kind is EventKind.DASH and packet:
                    self._packets += 1
                    self._publish_motion(stamp, packet)
                elif event.kind is EventKind.DOT and packet:
                    self._publish_buttons(stamp, packet)
                elif event.kind is EventKind.DISCONNECTED:
                    self.get_logger().warning(
                        'Bluetooth connection lost. If the robot was moving, expect it to keep '
                        'moving until the driver has reconnected: be ready to pick it up')
                elif event.kind is EventKind.WRITTEN:
                    self._slowest_write = max(self._slowest_write, event.took)
            self.core.tick(mono_now)
            detail = self.link.detail
        if detail != self._detail:
            self._detail = detail
            self.get_logger().info(detail)

    def _publish_motion(self, stamp, dash):
        odometry, pose = self.core.odometry, self.core.odometry.pose
        qz, qw = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._frame(self._odom_frame)
        odom.child_frame_id = self._frame(self._base_frame)
        odom.pose.pose.position.x = pose.x
        odom.pose.pose.position.y = pose.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = odometry.linear
        odom.twist.twist.angular.z = odometry.angular
        x, y, yaw = ODOM_VARIANCE
        covariance = _diagonal(6, [x, y, *[UNKNOWN_VARIANCE] * 3, yaw])
        odom.pose.covariance = covariance
        odom.twist.covariance = covariance
        self._odom_pub.publish(odom)

        if self._tf:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = odom.child_frame_id
            tf.transform.translation.x = pose.x
            tf.transform.translation.y = pose.y
            tf.transform.rotation = odom.pose.pose.orientation
            self._tf.sendTransform(tf)

        # The accelerometer comes in the other packet; use its latest sample.
        if self.core.dot:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self._frame('imu_link')
            imu.orientation_covariance[0] = -1.0       # no orientation estimate
            rate, accel = imu.angular_velocity, imu.linear_acceleration
            rate.x, rate.y, rate.z = dash.gyro
            accel.x, accel.y, accel.z = self.core.dot.accel
            imu.angular_velocity_covariance = _diagonal(3, [GYRO_VARIANCE] * 3)
            imu.linear_acceleration_covariance = _diagonal(3, [ACCEL_VARIANCE] * 3)
            self._imu_pub.publish(imu)

        for name, publisher, value in zip(RANGE_NAMES, self._range_pubs, dash.reflectance):
            message = Range()
            message.header.stamp = stamp
            message.header.frame_id = self._frame(f'range_{name}_link')
            message.radiation_type = Range.INFRARED
            message.field_of_view = RANGE_FOV
            message.min_range = protocol.RANGE_MIN
            message.max_range = protocol.RANGE_MAX
            message.range = protocol.reflectance_to_range(value)
            publisher.publish(message)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = [self._prefix + n for n in (
            'left_wheel_joint', 'right_wheel_joint', 'head_pan_joint', 'head_tilt_joint')]
        radius = self._config.wheel_diameter / 2
        joints.position = [
            *(travel / radius for travel in odometry.wheel_travel),
            dash.head_pan, dash.head_tilt]
        self._joints_pub.publish(joints)

    def _publish_buttons(self, stamp, dot):
        message = Joy()
        message.header.stamp = stamp
        message.header.frame_id = self._frame(self._base_frame)
        message.buttons = [int(b) for b in dot.buttons]
        self._buttons_pub.publish(message)

    def _on_diagnostics(self):
        with self._lock:
            core, now = self.core, time.monotonic()
            rate = self._packets / max(1e-3, now - self._packets_since)
            slowest, self._slowest_write = self._slowest_write, 0.0
            self._packets, self._packets_since = 0, now
            connected, reason = self.link.connected, core.blocked_reason()
            reason = reason or core.waiting
            dot = core.dot
            values = {
                'backend': self._backend,
                'link': self.link.detail,
                'sensor_rate_hz': f'{rate:.1f}',
                'reconnects': max(0, core.reconnects),
                'slowest_write_s': f'{slowest:.3f}',
                'bad_packets': core.bad_packets,
                'e_stop': core.estopped,
                'commanded_linear': f'{core.commanded[0]:.3f}',
                'commanded_angular': f'{core.commanded[1]:.3f}',
                'wheel_heading_minus_robot_heading': f'{core.odometry.heading_gap:.3f}',
            }
            if dot:
                values.update({
                    'picked_up': dot.picked_up, 'bump_or_stall': dot.bump_stall,
                    'status_flags': f'0x{dot.flags:02x}'})
        level, summary = DiagnosticStatus.OK, 'running'
        if not connected:
            level, summary = DiagnosticStatus.ERROR, reason
        elif reason:
            level, summary = DiagnosticStatus.WARN, reason
        elif rate == 0:
            level, summary = DiagnosticStatus.WARN, 'connected, but no sensor data'
        status = DiagnosticStatus(
            level=level, name=self.get_fully_qualified_name().lstrip('/') + ': robot',
            message=summary, hardware_id=self._address or f'dash-{self._backend}',
            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics_pub.publish(message)

    def shutdown(self):
        """Stop the robot and close the link."""
        with self._lock:
            self.core.set_estop(True)
            if not self.link.connected:
                self.get_logger().warning(
                    'the robot is not connected, so it could not be told to stop')
        self.link.close()


def main(args=None):
    """Run the driver until interrupted."""
    # Handle signals here: rclpy's own handler would invalidate the ROS context
    # before a running goal could be aborted and the robot stopped.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    interrupted = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: interrupted.set())

    node = DashNode()
    # A running goal occupies one thread; timers, cmd_vel and services need others.
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        while not interrupted.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.shutdown()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
