"""Differential-drive odometry. No ROS."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

# Chosen to give 0.192 mm per tick, measured once by camera, and 489 ticks per radian.
# The manufacturer's software has 0.0785 and 0.096. See doc/protocol.md.
WHEEL_DIAMETER = 0.0733   # m
TICKS_PER_REV = 1200
TRACK_WIDTH = 0.094       # m


@dataclass(frozen=True)
class Pose2D:
    """Planar pose, metres and radians."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def wrap_delta(previous, current, span):
    """Signed change of a counter that wraps every ``span``."""
    half = span / 2
    return (current - previous + half) % span - half


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def integrate(pose, distance, delta_yaw):
    """Move ``pose`` along a circular arc of the given length and turn."""
    half = delta_yaw / 2
    chord = distance * (math.sin(half) / half if abs(half) > 1e-9 else 1.0)
    heading = pose.yaw + half
    return Pose2D(pose.x + chord * math.cos(heading),
                  pose.y + chord * math.sin(heading),
                  normalize_angle(pose.yaw + delta_yaw))


class Odometry:
    """Integrates wheel ticks, with heading from the robot or from the wheels."""

    # Bluetooth delivers packets in bunches, so the time between two of them says
    # little. Velocity is measured across at least this many seconds.
    VELOCITY_WINDOW = 0.1

    def __init__(self, metres_per_tick, track_width, heading='robot',
                 left_sign=1, right_sign=1):
        if metres_per_tick <= 0 or track_width <= 0:
            raise ValueError('metres_per_tick and track_width must be positive')
        if heading not in ('robot', 'wheels'):
            raise ValueError("heading must be 'robot' or 'wheels'")
        self.metres_per_tick = metres_per_tick
        self.track_width = track_width
        self.heading = heading
        self.signs = (left_sign, right_sign)
        self.reset()
        self.forget_counters()

    def reset(self):
        """Return to the origin without disturbing the wheel counters."""
        self.pose = Pose2D()
        self.distance = 0.0       # signed path length
        self.turned = 0.0         # unwrapped heading
        self.wheel_travel = [0.0, 0.0]
        self.heading_gap = 0.0    # wheel heading minus robot heading
        self._clear_velocity()

    def forget_counters(self):
        """Call after a reconnect: the robot may have restarted its counters."""
        self._last = None
        self._clear_velocity()

    def _clear_velocity(self):
        self.linear = self.angular = 0.0
        self._history = deque()    # (stamp, distance, turned)

    def update(self, stamp, left_ticks, right_ticks, robot_theta):
        """Add one sample. The first after a (re)connect only sets the baseline."""
        previous, self._last = self._last, (stamp, left_ticks, right_ticks, robot_theta)
        if previous is None:
            self._measure_velocity(stamp)
            return
        left = wrap_delta(previous[1], left_ticks, 65536) * self.metres_per_tick * self.signs[0]
        right = wrap_delta(previous[2], right_ticks, 65536) * self.metres_per_tick * self.signs[1]
        distance = (left + right) / 2
        wheel_yaw = (right - left) / self.track_width
        robot_yaw = wrap_delta(previous[3], robot_theta, 65.536)
        self.heading_gap += wheel_yaw - robot_yaw
        delta_yaw = robot_yaw if self.heading == 'robot' else wheel_yaw
        self.pose = integrate(self.pose, distance, delta_yaw)
        self.distance += distance
        self.turned += delta_yaw
        self.wheel_travel[0] += left
        self.wheel_travel[1] += right
        self._measure_velocity(stamp)

    def _measure_velocity(self, stamp):
        history = self._history
        history.append((stamp, self.distance, self.turned))
        # Keep one sample at or beyond the window, and everything inside it.
        while len(history) > 2 and history[1][0] <= stamp - self.VELOCITY_WINDOW:
            history.popleft()
        elapsed = stamp - history[0][0]
        if elapsed >= self.VELOCITY_WINDOW - 1e-6:
            self.linear = (self.distance - history[0][1]) / elapsed
            self.angular = (self.turned - history[0][2]) / elapsed
