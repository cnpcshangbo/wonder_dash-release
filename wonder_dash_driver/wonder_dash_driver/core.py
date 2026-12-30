"""
Driver behaviour without ROS: limits, watchdog, e-stop, odometry, motions.

Everything takes the current time as an argument, so tests run faster than real
time. Not thread-safe: the caller serialises access.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import threading

from . import kinematics, protocol
from .link import EventKind


WAITING = 'waiting for cmd_vel to pause or send zero after an interruption'
WAITING_FOR_ZERO = 'waiting for cmd_vel to send zero, because the driver was started again'


@dataclass(frozen=True)
class DriverConfig:
    """Tunable behaviour. The ROS node exposes every field as a parameter."""

    max_linear: float = 0.2             # m/s
    max_angular: float = 1.0            # rad/s
    cmd_timeout: float = 0.5            # s without cmd_vel before stopping
    pause_time: float = 2.0             # s without cmd_vel that count as a pause
    sensor_timeout: float = 0.5         # s without wheel data before a motion aborts
    settle_time: float = 3.0            # s after connecting before the robot may move
    coast_time: float = 0.1             # s, how far ahead of the target a motion stops
    wait_for_zero: bool = False         # ignore cmd_vel until its first zero
    stop_when_lifted: bool = True
    drive_encoding: str = 'packed'
    packed_linear_lsb: float = protocol.PACKED_LINEAR_LSB
    packed_angular_lsb: float = protocol.PACKED_ANGULAR_LSB
    angular_sign: int = 1
    linear_accel: float = 0.5           # m/s^2, lin_ang encoding only
    angular_accel: float = 4.0          # rad/s^2, lin_ang encoding only
    wheel_diameter: float = kinematics.WHEEL_DIAMETER
    ticks_per_rev: int = kinematics.TICKS_PER_REV
    track_width: float = kinematics.TRACK_WIDTH
    left_tick_sign: int = 1
    right_tick_sign: int = 1
    heading_source: str = 'robot'

    def __post_init__(self):
        """Reject values that would make the robot unsafe or the maths wrong."""
        if self.pause_time < 0.5:
            raise ValueError('pause_time below 0.5 s would take a busy computer for a pause')
        for name in ('max_linear', 'max_angular', 'cmd_timeout', 'pause_time', 'sensor_timeout',
                     'packed_linear_lsb', 'packed_angular_lsb', 'linear_accel',
                     'angular_accel', 'wheel_diameter', 'ticks_per_rev', 'track_width'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f'{name} must be a positive number, got {value}')
        for name in ('settle_time', 'coast_time'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0):
                raise ValueError(f'{name} must not be negative, got {value}')
        for name in ('angular_sign', 'left_tick_sign', 'right_tick_sign'):
            if getattr(self, name) not in (-1, 1):
                raise ValueError(f'{name} must be 1 or -1')
        protocol.DriveEncoding(self.drive_encoding)


class MotionState(Enum):
    """Life cycle of a closed-loop motion."""

    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    ABORTED = 'aborted'
    CANCELED = 'canceled'


@dataclass(frozen=True)
class MotionLimits:
    """Units are metres for a drive and radians for a turn."""

    still: float          # less movement than this is standing still
    min_speed: float      # slowest speed that still moves the robot
    gain: float           # 1/s, slows down near the target
    wrong_way: float      # abort after moving this far the wrong way
    stall_progress: float  # must move this far...
    stall_time: float = 1.5  # ...in this time


DRIVE_LIMITS = MotionLimits(0.001, 0.04, 2.0, 0.03, 0.005)
TURN_LIMITS = MotionLimits(math.radians(0.4), 0.35, 2.5, math.radians(10), math.radians(2))


class Motion:
    """Drive a distance or turn an angle, using wheel and heading feedback."""

    STANDSTILL = 0.3        # s without movement that count as standing still
    MAX_WAIT = 1.5          # s, then report the position anyway

    def __init__(self, axis, target, speed, timeout, now, start, coast_time):
        self.axis = axis                # 'linear' or 'angular'
        self.limits = DRIVE_LIMITS if axis == 'linear' else TURN_LIMITS
        self.target = target
        self.speed = speed
        self.deadline = now + timeout
        self.started = now
        self.state = MotionState.RUNNING
        self.reason = ''
        self.progress = 0.0             # signed, same units as target
        self.finished = threading.Event()
        self._start = start
        self._coast_time = coast_time
        self._best = (now, 0.0)
        self._stopping = None           # when the stop was sent
        self._moved = None              # (time, progress) of the last movement after it

    def step(self, position, velocity, now):
        """
        Return the speed to command, or None once the motion has ended.

        It ends when the robot stands still, not when the stop is sent, so that
        "progress" is where the robot really is.
        """
        lim = self.limits
        self.progress = position - self._start
        if self._stopping is not None:
            if abs(self.progress - self._moved[1]) > lim.still:
                self._moved = (now, self.progress)
            if (now - self._moved[0] >= self.STANDSTILL
                    or now - self._stopping >= self.MAX_WAIT):
                return self.finish(MotionState.SUCCEEDED, 'target reached')
            return 0.0
        direction = math.copysign(1.0, self.target)
        done = self.progress * direction
        remaining = abs(self.target) - done
        if remaining <= max(0.0, velocity * direction) * self._coast_time:
            self._stopping, self._moved = now, (now, self.progress)
            return 0.0
        if done < -lim.wrong_way:
            return self.finish(
                MotionState.ABORTED,
                'moving the wrong way: check angular_sign and the tick signs')
        if now >= self.deadline:
            return self.finish(MotionState.ABORTED, 'timed out')
        if done > self._best[1] + lim.stall_progress:
            self._best = (now, done)
        elif now - self._best[0] > lim.stall_time:
            return self.finish(MotionState.ABORTED, 'stalled: no progress')
        speed = max(lim.min_speed, min(self.speed, lim.gain * remaining))
        return direction * min(speed, self.speed)

    def finish(self, state, reason):
        """End the motion. Later calls have no effect."""
        if self.state is MotionState.RUNNING:
            self.state, self.reason = state, reason
            self.finished.set()


class MotionRejected(ValueError):
    """The motion cannot start. The message says why."""


class DashCore:
    """Turns velocity requests into packets and packets into state."""

    REFRESH_PERIOD = 0.1   # s between repeats of an unchanged drive command
    STOP_REPEATS = 5       # a lost "stop" is dangerous, so say it more than once
    LONGEST_TICK = 0.1     # s of silence that one tick can add, however late it comes

    def __init__(self, link, config=None):
        self.link = link
        self.config = cfg = config or DriverConfig()
        self.odometry = kinematics.Odometry(
            math.pi * cfg.wheel_diameter / cfg.ticks_per_rev, cfg.track_width,
            cfg.heading_source, cfg.left_tick_sign, cfg.right_tick_sign)
        self.estopped = False
        self.dot = None
        self.dash = None
        self.dash_stamp = -math.inf
        self.motion = None
        self.bad_packets = 0
        self.reconnects = -1            # the first connection is not a reconnect
        self._velocity = (0.0, 0.0)
        self._velocity_stamp = -math.inf
        # Seconds without cmd_vel, as far as this driver was awake to notice.
        self._silence = math.inf
        self._ticked = -math.inf
        self._refused = False           # see command_velocity
        self._needs_zero = cfg.wait_for_zero
        self._settling = False          # connected less than settle_time ago
        self._settled_at = -math.inf
        self._stops_left = 0
        self._refreshed = -math.inf

    # --- requests ---

    @property
    def lifted(self):
        """Whether the robot reports being held and that should stop it."""
        return bool(self.config.stop_when_lifted and self.dot and self.dot.picked_up)

    def blocked_reason(self):
        """Why the robot must not move right now, or an empty string."""
        if self.estopped:
            return 'emergency stop is active'
        if not self.link.connected or self.link.sessions != self.reconnects + 1:
            # Or it is a new connection whose event has not been handled yet.
            return 'robot is not connected'
        if self._settling:
            return f'robot connected less than {self.config.settle_time:g} s ago'
        if self.lifted:
            return 'robot is lifted'
        return ''

    @property
    def waiting(self):
        """Why cmd_vel is ignored although the robot may move, or an empty string."""
        if self._needs_zero:
            return WAITING_FOR_ZERO
        if self._refused and self._silence <= self.config.pause_time:
            return WAITING
        return ''

    def command_velocity(self, linear, angular, now):
        """
        Handle one cmd_vel message. It takes over from a running motion.

        Returns why the robot does not follow it, or an empty string. Once
        commands have been refused, they stay refused until they pause or say
        stop. Otherwise a program that keeps publishing would restart the robot
        the moment it reconnects or is put down. On a busy computer commands can stop
        arriving for a moment although the program goes on. So a pause is longer than
        cmd_timeout, and time in which the driver itself hung does not count.

        With wait_for_zero only a stop will do at first. After a crash it can take
        seconds until the new driver hears a program that publishes all along, and
        there can be gaps. So its silence says nothing.
        """
        self.cancel_motion('replaced by cmd_vel', MotionState.ABORTED)
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self._halt()
            raise protocol.ProtocolError('cmd_vel contains NaN or infinity; stopping')
        stop = linear == 0 and angular == 0
        if stop:
            self._needs_zero = False
        if stop or not self.waiting:
            self._refused = False
        self._silence = 0.0
        self._velocity_stamp = now
        reason = self.blocked_reason()
        if reason:
            self._refused = not stop
        else:
            reason = self.waiting
        if reason:
            self._halt()
        else:
            self._drive(linear, angular)
        return reason

    def set_estop(self, active):
        """Latch or release the emergency stop. Releasing never starts motion."""
        self.estopped = active
        if active:
            self._refused = True    # even if no cmd_vel arrives before the release
        self.cancel_motion('emergency stop', MotionState.ABORTED)
        self._halt()

    def start_motion(self, axis, target, speed, timeout, now):
        """Begin a closed-loop drive (metres) or turn (radians)."""
        reason = self.blocked_reason()
        if not reason and self.motion:
            reason = 'another motion is running'
        if not reason and now - self.dash_stamp > self.config.sensor_timeout:
            reason = 'no recent wheel data'
        if not reason and not all(math.isfinite(v) for v in (target, speed, timeout)):
            reason = 'goal contains NaN or infinity'
        if not reason and (speed < 0 or timeout < 0):
            reason = 'speed and time allowance must not be negative'
        if reason:
            raise MotionRejected(reason)
        limit = self.config.max_linear if axis == 'linear' else self.config.max_angular
        speed = min(speed, limit) if speed else limit
        if not timeout:
            timeout = 3.0 + 3.0 * abs(target) / speed
        self.motion = Motion(axis, target, speed, timeout, now, self._position(axis),
                             self.config.coast_time)
        return self.motion

    def cancel_motion(self, reason, state=MotionState.CANCELED):
        """Stop the running motion, if any."""
        if self.motion:
            self.motion.finish(state, reason)
            self.motion = None
            self._halt()

    def reset_pose(self):
        """Move the odometry origin to the robot."""
        self.cancel_motion('pose was reset', MotionState.ABORTED)
        self.odometry.reset()

    # --- inputs and time ---

    def handle(self, event):
        """Process one link event. Returns the decoded packet, if it was one."""
        if event.kind is EventKind.CONNECTED:
            self.reconnects += 1
            self._settling = True
            self._settled_at = event.stamp + self.config.settle_time
            self._halt()
        elif event.kind is EventKind.DISCONNECTED:
            self.cancel_motion('robot disconnected', MotionState.ABORTED)
            self.odometry.forget_counters()
            self._velocity = (0.0, 0.0)
            self._refused = True
            self.dot = self.dash = None
        elif event.kind in (EventKind.DOT, EventKind.DASH):
            try:
                return self._decode(event)
            except protocol.ProtocolError:
                self.bad_packets += 1
        return None

    def _decode(self, event):
        if event.kind is EventKind.DOT:
            self.dot = protocol.decode_dot(event.data)
            if self.lifted:
                self._refused = True
                self.cancel_motion('robot is lifted', MotionState.ABORTED)
                if self.moving:
                    self._halt()
            return self.dot
        self.dash = protocol.decode_dash(event.data)
        self.dash_stamp = event.stamp
        self.odometry.update(event.stamp, self.dash.left_ticks, self.dash.right_ticks,
                             self.dash.pose_theta)
        return self.dash

    def tick(self, now):
        """Run the watchdog and motions, and refresh the drive command."""
        self._silence += min(now - self._ticked, self.LONGEST_TICK)
        self._ticked = now
        if self._settling:
            # New connections tend to drop within 3 s, and the robot would drive on. So
            # wait, and keep sending stops in case it is commands that end them.
            self._settling = now < self._settled_at
            self._stops_left = max(1, self._stops_left)
        if self.motion:
            self._step_motion(now)
        elif self.moving and now - self._velocity_stamp > self.config.cmd_timeout:
            self._halt()
        if ((self.moving or self._stops_left)
                and now - self._refreshed >= self.REFRESH_PERIOD):
            self._refreshed = now
            self._stops_left = max(0, self._stops_left - 1)
            self.link.set_velocity(self._packet())

    def _step_motion(self, now):
        if now - self.dash_stamp > self.config.sensor_timeout:
            self.cancel_motion('no recent wheel data', MotionState.ABORTED)
            return
        motion = self.motion
        odometry = self.odometry
        velocity = odometry.linear if motion.axis == 'linear' else odometry.angular
        speed = motion.step(self._position(motion.axis), velocity, now)
        if speed is None:
            self.motion = None
            self._halt()
        elif speed == 0:
            if self.moving:
                self._halt()
        elif motion.axis == 'linear':
            self._drive(speed, 0.0)
        else:
            self._drive(0.0, speed)

    # --- helpers ---

    @property
    def moving(self):
        """Whether the last command was anything but a stop."""
        return self._velocity != (0.0, 0.0)

    @property
    def commanded(self):
        """Return the velocity after limits, as (m/s, rad/s)."""
        return self._velocity

    def _position(self, axis):
        return self.odometry.distance if axis == 'linear' else self.odometry.turned

    def _drive(self, linear, angular):
        # Scale both axes together so that limiting never changes the arc.
        cfg = self.config
        scale = max(1.0, abs(linear) / cfg.max_linear, abs(angular) / cfg.max_angular)
        velocity = (linear / scale, angular / scale)
        if velocity == (0.0, 0.0):
            self._halt()
            return
        self._stops_left = 0
        changed, self._velocity = velocity != self._velocity, velocity
        if changed:
            self.link.set_velocity(self._packet())

    def _halt(self):
        self._velocity = (0.0, 0.0)
        self._stops_left = self.STOP_REPEATS
        self.link.set_velocity(protocol.STOP_PACKET)

    def _packet(self):
        cfg = self.config
        return protocol.encode_velocity(
            *self._velocity, cfg.drive_encoding, linear_lsb=cfg.packed_linear_lsb,
            angular_lsb=cfg.packed_angular_lsb, angular_sign=cfg.angular_sign,
            linear_accel=cfg.linear_accel, angular_accel=cfg.angular_accel)
