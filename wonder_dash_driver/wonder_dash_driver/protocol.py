"""
Dash BLE wire format. Pure functions, no ROS and no Bluetooth.

The protocol is not documented by the manufacturer. The layouts here were
worked out by other open-source projects (see NOTICE) and disagree in places.
Where they disagree, doc/protocol.md records the evidence, and the choice is a
parameter rather than a guess baked into the code.

Conventions follow REP-103: x forward, y left, z up, counter-clockwise positive.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import struct

SERVICE_UUID = 'af237777-879d-6186-1f49-deca0e85d9c1'
COMMAND_UUID = 'af230002-879d-6186-1f49-deca0e85d9c1'
DOT_SENSOR_UUID = 'af230003-879d-6186-1f49-deca0e85d9c1'   # accelerometer, buttons
DASH_SENSOR_UUID = 'af230006-879d-6186-1f49-deca0e85d9c1'  # gyro, wheels, proximity

PACKET_LEN = 20

# Command identifiers (first byte of a write).
CMD_DRIVE = 0x02
CMD_NECK_RGB = 0x03
CMD_TAIL = 0x04
CMD_EYE_BRIGHTNESS = 0x08
CMD_LEFT_EAR_RGB = 0x0B
CMD_RIGHT_EAR_RGB = 0x0C
CMD_SOUND = 0x18
CMD_SOUND_STOP = 0x1A
CMD_LINEAR_ANGULAR = 0x25

STOP_PACKET = bytes((CMD_DRIVE, 0, 0, 0))

# Scales of the 0x25 command, from the manufacturer's library.
LIN_ANG_LINEAR_LSB = 0.002    # m/s per count
LIN_ANG_ANGULAR_LSB = 0.008   # rad/s per count
LIN_ANG_MAX_COUNTS = (750, 1000)

# Scales of the 0x02 command, the same as those of 0x25. One robot's own sensors gave
# 1.9-2.0 mm/s per count at 50, 100 and 200, and 7.4-8.0 mrad/s at 60 and 120. Not
# checked with a tape measure yet: see doc/protocol.md.
PACKED_LINEAR_LSB = 0.0019    # m/s per count
PACKED_ANGULAR_LSB = 0.008    # rad/s per count

ACCEL_LSB = 9.80665 * 2.0 / 2047.0            # m/s^2 per count (+/-2 g)
GYRO_LSB = math.radians(500.0) / 2047.0       # rad/s per count (+/-500 deg/s)
HEAD_LSB = 0.01                               # rad per count


class ProtocolError(ValueError):
    """A packet could not be encoded or decoded."""


class DriveEncoding(str, Enum):
    """
    How a velocity command is written.

    PACKED      0x02, both axes in one packet, 11-bit two's complement. Used by
                four other projects.
    LIN_ANG     0x25, physical units plus acceleration limits. Taken from a
                disassembly of the manufacturer's library.
    """

    PACKED = 'packed'
    LIN_ANG = 'lin_ang'


def _clamp(value, low, high):
    return max(low, min(high, value))


def _counts(value, lsb, limit):
    return int(_clamp(round(value / lsb), -limit, limit))


def _signed(value, bits):
    """Interpret the low ``bits`` of ``value`` as two's complement."""
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value


def _pack_axes(linear, angular):
    linear &= 0x7FF
    angular &= 0x7FF
    return (linear & 0xFF, angular & 0xFF, (linear >> 8) | ((angular >> 8) << 3))


def encode_drive_packed(linear, angular):
    """Encode raw signed counts for both axes in one 0x02 packet."""
    for value in (linear, angular):
        if not -1024 <= value <= 1023:
            raise ProtocolError(f'drive count {value} does not fit in 11 bits')
    return bytes((CMD_DRIVE, *_pack_axes(linear, angular)))


def encode_lin_ang(linear, angular, linear_accel, angular_accel):
    """Encode a 0x25 command from SI units."""
    lin = _counts(linear, LIN_ANG_LINEAR_LSB, LIN_ANG_MAX_COUNTS[0])
    ang = _counts(angular, LIN_ANG_ANGULAR_LSB, LIN_ANG_MAX_COUNTS[1])
    lin_acc = int(_clamp(round(linear_accel * 100.0), 0, 1023))
    ang_acc = int(_clamp(round(angular_accel * 1000.0 / 64.0), 0, 1023))
    return bytes((
        CMD_LINEAR_ANGULAR, *_pack_axes(lin, ang),
        lin_acc & 0xFF, ang_acc & 0xFF, (lin_acc >> 8) | ((ang_acc >> 8) << 2)))


def encode_velocity(linear, angular, encoding=DriveEncoding.PACKED, *,
                    linear_lsb=PACKED_LINEAR_LSB, angular_lsb=PACKED_ANGULAR_LSB,
                    angular_sign=1, linear_accel=0.5, angular_accel=4.0):
    """
    Encode a body velocity (m/s, rad/s, counter-clockwise positive).

    ``angular_sign`` is -1 for robots whose raw positive count turns clockwise.
    """
    if not (math.isfinite(linear) and math.isfinite(angular)):
        raise ProtocolError('velocity must be finite')
    encoding = DriveEncoding(encoding)
    angular = angular * angular_sign
    if linear == 0 and angular == 0:
        return STOP_PACKET
    if encoding is DriveEncoding.LIN_ANG:
        return encode_lin_ang(linear, angular, linear_accel, angular_accel)
    return encode_drive_packed(_counts(linear, linear_lsb, 1023),
                               _counts(angular, angular_lsb, 1023))


# --- lights and sound -------------------------------------------------------

_RGB_COMMANDS = {
    'neck': CMD_NECK_RGB, 'left_ear': CMD_LEFT_EAR_RGB, 'right_ear': CMD_RIGHT_EAR_RGB}
LIGHT_NAMES = (*_RGB_COMMANDS, 'tail', 'eye')

# Built-in clips, by the names bleak-dash gave them. 14-byte file identifiers.
SOUNDS = {
    'hi': b'SYSTDASH_HI_VO',
    'bye': b'SYSTBO_V7_VARI',
    'okay': b'SYSTBO_OKAY_03',
    'ohno': b'SYSTV7_OHNO_09',
    'tada': b'SYSTTAH_DAH_01',
    'wee': b'SYSTEXCITED_01',
    'yawn': b'SYSTBO_V7_YAWN',
    'charge': b'SYSTCHARGE_03',
    'cat': b'SYSTFX_CAT_01',
    'dog': b'SYSTFX_DOG_02',
    'dino': b'SYSTDINOSAUR_3',
    'lion': b'SYSTFX_LION_01',
    'train': b'SYSTTRAIN_WHIS',
    'confused': b'SYSTCONFUSED_1',
}


def _unit_byte(value):
    if not math.isfinite(value):
        raise ProtocolError('light values must be finite')
    return int(round(_clamp(value, 0.0, 1.0) * 255))


def encode_light(name, red, green, blue):
    """
    Encode a light command. Components are 0..1.

    The tail and eye LEDs have brightness only; the largest component is used.
    """
    rgb = [_unit_byte(c) for c in (red, green, blue)]
    if name in _RGB_COMMANDS:
        return bytes((_RGB_COMMANDS[name], *rgb))
    if name == 'tail':
        return bytes((CMD_TAIL, max(rgb)))
    if name == 'eye':
        return bytes((CMD_EYE_BRIGHTNESS, max(rgb)))
    raise ProtocolError(f'unknown light {name!r}; expected one of {", ".join(LIGHT_NAMES)}')


def encode_sound(name):
    """Play a built-in sound. An empty name stops the current one."""
    if not name:
        return bytes((CMD_SOUND_STOP,))
    if name not in SOUNDS:
        raise ProtocolError(f'unknown sound {name!r}; expected one of {", ".join(SOUNDS)}')
    return bytes((CMD_SOUND,)) + SOUNDS[name].ljust(14, b'\0') + b'\x0b\0\0\0'


# --- sensors ----------------------------------------------------------------

@dataclass(frozen=True)
class DotSensors:
    """The stream Dash shares with Dot: accelerometer, buttons, status flags."""

    seq: int
    accel: tuple            # m/s^2, x forward, y left, z up
    buttons: tuple          # main, 1, 2, 3
    picked_up: bool
    bump_stall: bool
    sound_playing: bool
    flags: int              # the whole status byte; see doc/protocol.md
    mic_level: int


@dataclass(frozen=True)
class DashSensors:
    """The Dash-only stream: gyro, proximity, robot pose, wheels, head."""

    seq: int
    gyro: tuple             # rad/s, x y z
    reflectance: tuple      # front left, front right, rear; 0..255, larger is closer
    pose_x: float           # m, wraps at +/-2.048
    pose_y: float           # m, wraps at +/-2.048
    pose_theta: float       # rad, wraps at +/-32.768
    left_ticks: int         # signed 16 bit, wraps
    right_ticks: int
    head_pan: float         # rad
    head_tilt: float        # rad


def _check(data):
    if len(data) != PACKET_LEN:
        raise ProtocolError(f'expected {PACKET_LEN} bytes, got {len(data)}')
    return bytes(data)


def _nibble12(nibble, low):
    return _signed(((nibble & 0xF) << 8) | low, 12)


def decode_dot(data):
    """Decode a notification from ``DOT_SENSOR_UUID``."""
    d = _check(data)
    flags = d[11]
    return DotSensors(
        seq=d[0] >> 4,
        accel=(_nibble12(d[4] >> 4, d[2]) * ACCEL_LSB,
               _nibble12(d[4], d[3]) * ACCEL_LSB,
               _nibble12(d[5] >> 4, d[6]) * ACCEL_LSB),
        buttons=tuple(bool(d[8] & bit) for bit in (0x10, 0x20, 0x40, 0x80)),
        picked_up=bool(flags & 0x04),
        bump_stall=bool(flags & 0x08),
        sound_playing=bool(flags & 0x02),
        flags=flags,
        mic_level=d[7])


def decode_dash(data):
    """Decode a notification from ``DASH_SENSOR_UUID``."""
    d = _check(data)
    theta, left, right = struct.unpack_from('<hhh', d, 12)
    return DashSensors(
        seq=d[0] >> 4,
        gyro=(_nibble12(d[4], d[5]) * GYRO_LSB,
              _nibble12(d[4] >> 4, d[3]) * GYRO_LSB,
              _nibble12(d[0], d[2]) * GYRO_LSB),
        reflectance=(d[7], d[6], d[8]),
        pose_x=_nibble12(d[9] >> 4, d[10]) * 0.001,
        pose_y=_nibble12(d[9], d[11]) * 0.001,
        pose_theta=theta * 0.001,
        left_ticks=left,
        right_ticks=right,
        head_pan=_nibble12(0xF if d[18] & 1 else 0, d[19]) * HEAD_LSB,
        head_tilt=-(_signed(d[18], 8) >> 1) * HEAD_LSB)


# --- proximity ---------------------------------------------------------------

RANGE_MIN = 0.062   # m, the fit below at full reflectance
RANGE_MAX = 0.30    # m, the fit below at the lowest usable reflectance
_MIN_REFLECTANCE = 10


def reflectance_to_range(value):
    """
    Approximate distance in metres, or infinity when nothing is seen.

    A published fit for one rear sensor against one surface. The real distance
    depends strongly on colour and material, so treat it as "near" or "far".
    """
    if value < _MIN_REFLECTANCE:
        return math.inf
    return 0.01 * (48.7536 * math.exp(-value / 6.19267)
                   + 16.9606 * math.exp(-value / 54.453) + 6.05125)
