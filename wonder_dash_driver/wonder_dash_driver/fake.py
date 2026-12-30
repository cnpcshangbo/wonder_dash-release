"""
A simulated Dash that speaks the wire format, for development without a robot.

It checks that the driver is consistent with doc/protocol.md. It cannot show
that the documented protocol matches a real robot.
"""
from __future__ import annotations

import math
import struct
import time

from . import kinematics, protocol
from .kinematics import integrate, Pose2D
from .link import Event, EventKind, Link


def _s11(low, high):
    value = (high & 7) << 8 | low
    return value - 2048 if value > 1023 else value


def _s12(value):
    return max(-2048, min(2047, round(value))) & 0xFFF


def _s16(value):
    return (round(value) + 32768) % 65536 - 32768


class FakeDash(Link):
    """Simulated robot and link in one. Time only advances through ``poll``."""

    ACCEL = (0.5, 6.0)      # m/s^2, rad/s^2

    def __init__(self, rate=25.0, packed_linear_lsb=protocol.PACKED_LINEAR_LSB,
                 packed_angular_lsb=protocol.PACKED_ANGULAR_LSB, angular_sign=1,
                 left_tick_sign=1, start_theta=0.0, latency=0.1):
        self.period = 1.0 / rate
        self.lsb = (packed_linear_lsb, packed_angular_lsb)
        self.angular_sign = angular_sign
        self.left_tick_sign = left_tick_sign
        self.latency = latency        # s from a command to its effect, as on a real robot
        self._due = []                # (time, target velocity) not in effect yet
        self.metres_per_tick = (math.pi * kinematics.WHEEL_DIAMETER
                                / kinematics.TICKS_PER_REV)
        # Faults that a test or a user can switch on.
        self.stalled = False
        self.lifted = False
        self.silent = False           # connected, but no notifications
        self.buttons = (False,) * 4
        self.reflectance = (0, 0, 0)  # front left, front right, rear
        # Ground truth.
        self.pose = Pose2D()
        self.velocity = [0.0, 0.0]
        self.wheels = [0.0, 0.0]      # metres rolled, left and right
        self.theta = start_theta      # unwrapped
        self.received = []
        self.device_address = 'simulated'
        self._target = (0.0, 0.0)
        self._events = []
        self._now = None
        self._next_packet = 0.0
        self._seq = 0

    # --- link interface ---

    def start(self):
        """Connect at once. Like BleLink, stop the robot first."""
        self.connected = True
        self.sessions += 1
        self.set_velocity(protocol.STOP_PACKET)
        self.detail = 'simulated robot'
        self._events.append((EventKind.CONNECTED, b''))

    def close(self):
        """Stop and disconnect."""
        self.set_velocity(protocol.STOP_PACKET)
        self.connected = False

    def drop(self):
        """Lose the connection. Like the real robot, keep the last velocity."""
        self.connected = False
        self.detail = 'simulated connection loss'
        self._events.append((EventKind.DISCONNECTED, b''))

    def send(self, packet):
        """Accept any command."""
        if self.connected:
            self.last_written = bytes(packet)
            self.received.append(self.last_written)
            self._execute(packet)

    set_velocity = send

    def poll(self, now=None):
        """Advance the simulation to ``now`` and return what the robot sent."""
        now = time.monotonic() if now is None else now
        if self._now is None:
            self._now = self._next_packet = now
        events = [Event(now, kind, data) for kind, data in self._events]
        self._events.clear()
        while self._next_packet <= now:
            self._simulate(self._next_packet - self._now)
            self._now = self._next_packet
            self._next_packet += self.period
            if self.connected and not self.silent:
                self._seq = (self._seq + 1) % 16
                events.append(Event(self._now, EventKind.DOT, self.dot_packet()))
                events.append(Event(self._now, EventKind.DASH, self.dash_packet()))
        return events

    # --- physics ---

    def _execute(self, packet):
        if packet[0] == protocol.CMD_DRIVE:
            linear, angular = (_s11(packet[1], packet[3]) * self.lsb[0],
                               _s11(packet[2], packet[3] >> 3) * self.lsb[1])
        elif packet[0] == protocol.CMD_LINEAR_ANGULAR:
            linear = _s11(packet[1], packet[3]) * protocol.LIN_ANG_LINEAR_LSB
            angular = _s11(packet[2], packet[3] >> 3) * protocol.LIN_ANG_ANGULAR_LSB
        else:
            return
        self._due.append(((self._now or 0.0) + self.latency,
                          (linear, angular * self.angular_sign)))

    def _simulate(self, dt):
        while self._due and self._due[0][0] <= self._now + dt:
            self._target = self._due.pop(0)[1]
        target = (0.0, 0.0) if self.stalled else self._target
        for axis in (0, 1):
            step = self.ACCEL[axis] * dt
            error = target[axis] - self.velocity[axis]
            self.velocity[axis] += max(-step, min(step, error))
        distance, turned = self.velocity[0] * dt, self.velocity[1] * dt
        if not self.lifted:
            self.pose = integrate(self.pose, distance, turned)
            self.theta += turned
        half = turned * kinematics.TRACK_WIDTH / 2
        self.wheels[0] += distance - half
        self.wheels[1] += distance + half

    # --- packets, the inverse of protocol.decode_* ---

    def dot_packet(self):
        """Encode the accelerometer, button and status notification."""
        x, y, z = (_s12(a / protocol.ACCEL_LSB) for a in (0.0, 0.0, 9.80665))
        buttons = sum(bit for bit, on in zip((0x10, 0x20, 0x40, 0x80), self.buttons) if on)
        flags = 0x24 if self.lifted else 0x30
        if self.stalled and self._target != (0.0, 0.0):
            flags |= 0x08
        return bytes((self._seq << 4, 0, x & 0xFF, y & 0xFF, (x >> 8) << 4 | y >> 8,
                      (z >> 8) << 4, z & 0xFF, 0, buttons, 0, 0, flags)) + bytes(8)

    def dash_packet(self):
        """Encode the gyro, proximity, pose and wheel notification."""
        yaw_rate = _s12(self.velocity[1] / protocol.GYRO_LSB)
        x, y = (round(v * 1000) & 0xFFF for v in (self.pose.x, self.pose.y))
        ticks = [_s16(w / self.metres_per_tick) for w in self.wheels]
        ticks[0] = _s16(ticks[0] * self.left_tick_sign)
        left, right, rear = self.reflectance
        return bytes((self._seq << 4 | yaw_rate >> 8, 0, yaw_rate & 0xFF, 0, 0, 0,
                      right, left, rear, (x >> 8) << 4 | y >> 8, x & 0xFF, y & 0xFF
                      )) + struct.pack('<hhh', _s16(self.theta * 1000), *ticks) + bytes(2)
