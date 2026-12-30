import math

import pytest
from wonder_dash_driver import protocol as p

# Notifications recorded from real robots by the morseapi project (see NOTICE).
DASH_CAPTURE = bytes.fromhex('809600ffffff0101ff0f34ed9ce1fce55c190405')
DOT_CAPTURE = bytes.fromhex('8000d227f030bc0000000030ff35e30800000000')


@pytest.mark.parametrize('linear, angular, expected', [
    (0, 0, '000000'),
    (300, 0, '2c0001'),
    (-200, 0, '380007'),
    (0, 200, '00c800'),
    (0, -200, '003838'),
    (300, -200, '2c3839'),
])
def test_packed_drive_matches_published_vectors(linear, angular, expected):
    assert p.encode_drive_packed(linear, angular).hex() == '02' + expected


def test_packed_drive_rejects_overflow():
    with pytest.raises(p.ProtocolError):
        p.encode_drive_packed(1024, 0)


def test_velocity_scales_and_signs():
    kwargs = {'linear_lsb': 0.002, 'angular_lsb': 0.01}
    assert p.encode_velocity(0.2, 1.0, **kwargs) == p.encode_drive_packed(100, 100)
    assert (p.encode_velocity(0.2, 1.0, angular_sign=-1, **kwargs)
            == p.encode_drive_packed(100, -100))


@pytest.mark.parametrize('encoding', list(p.DriveEncoding))
def test_zero_velocity_is_always_the_stop_packet(encoding):
    assert p.encode_velocity(0.0, 0.0, encoding) == bytes.fromhex('02000000')


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_velocity_must_be_finite(bad):
    with pytest.raises(p.ProtocolError):
        p.encode_velocity(bad, 0.0)
    with pytest.raises(p.ProtocolError):
        p.encode_velocity(0.0, bad)


def test_lin_ang_fields():
    # 0.2 m/s = 100, -1.6 rad/s = -200, 0.5 m/s^2 = 50, 32 rad/s^2 = 500 counts
    packet = p.encode_velocity(0.2, -1.6, p.DriveEncoding.LIN_ANG,
                               linear_accel=0.5, angular_accel=32.0)
    assert packet == bytes((0x25, 100, 0x38, 0x38, 50, 500 & 0xFF, (500 >> 8) << 2))


def test_lin_ang_clamps_to_the_library_limits():
    packet = p.encode_lin_ang(99.0, 0.0, 99.0, 0.0)
    assert packet[1] | (packet[3] & 7) << 8 == 750
    assert packet[4] | (packet[6] & 3) << 8 == 1023


def test_light_encoding():
    assert p.encode_light('neck', 1.0, 0.0, 0.5) == bytes((0x03, 255, 0, 128))
    assert p.encode_light('tail', 0.2, 1.0, 0.0) == bytes((0x04, 255))
    assert p.encode_light('eye', 2.0, 0.0, 0.0) == bytes((0x08, 255))
    with pytest.raises(p.ProtocolError):
        p.encode_light('nose', 0, 0, 0)
    with pytest.raises(p.ProtocolError):
        p.encode_light('neck', math.nan, 0, 0)


def test_every_sound_is_one_well_formed_packet():
    for name in p.SOUNDS:
        packet = p.encode_sound(name)
        assert len(packet) == 19 and packet[:5] == b'\x18SYST', name
    assert p.encode_sound('okay').hex() == '1853595354424f5f4f4b41595f30330b000000'
    assert p.encode_sound('') == b'\x1a'
    with pytest.raises(p.ProtocolError):
        p.encode_sound('nope')


def test_dot_capture():
    s = p.decode_dot(DOT_CAPTURE)
    assert s.seq == 8
    assert s.buttons == (False, False, False, False)
    assert (s.flags, s.picked_up, s.bump_stall) == (0x30, False, False)
    # The robot stood still, so the reading is gravity, mostly along z.
    assert 9.0 < math.hypot(*s.accel) < 10.0
    assert s.accel[2] > 9.0


@pytest.mark.parametrize('packet, picked_up', [
    # Recorded on 2026-12-25 from one Dash.
    ('b00018f90f402e000000003001845c0800000000', False),    # standing
    ('a00076caef30d5000000002400afda0800000000', True),     # held
])
def test_picked_up_on_a_real_robot(packet, picked_up):
    assert p.decode_dot(bytes.fromhex(packet)).picked_up is picked_up


def test_default_scales_match_the_first_measurement():
    # 120 counts turned a real robot at about 0.95 rad/s, counter-clockwise.
    assert p.encode_velocity(0.0, 0.95) == p.encode_drive_packed(0, 119)


def test_dash_capture():
    s = p.decode_dash(DASH_CAPTURE)
    assert s.seq == 8
    assert s.reflectance == (1, 1, 255)      # front left, front right, rear
    assert (s.left_ticks, s.right_ticks) == (-6660, 6492)
    assert s.head_pan == pytest.approx(0.05)
    assert s.pose_theta == pytest.approx(-7.780)


@pytest.mark.parametrize('decode', [p.decode_dash, p.decode_dot])
@pytest.mark.parametrize('length', [0, 19, 21])
def test_wrong_length_is_an_error(decode, length):
    with pytest.raises(p.ProtocolError):
        decode(bytes(length))


def test_range_is_monotonic_and_within_the_advertised_limits():
    ranges = [p.reflectance_to_range(r) for r in range(256)]
    assert all(math.isinf(r) for r in ranges[:10])
    seen = ranges[10:]
    assert all(a > b for a, b in zip(seen, seen[1:]))
    assert p.RANGE_MIN <= seen[-1] and seen[0] <= p.RANGE_MAX
