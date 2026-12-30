import math

import pytest
from wonder_dash_driver.kinematics import integrate, Odometry, Pose2D, wrap_delta


@pytest.mark.parametrize('previous, current, span, expected', [
    (32767, -32768, 65536, 1),
    (-32768, 32767, 65536, -1),
    (10, 4, 65536, -6),
    (32.7, -32.7, 65.536, 0.136),
])
def test_wrap_delta(previous, current, span, expected):
    assert wrap_delta(previous, current, span) == pytest.approx(expected)


def test_quarter_circle():
    pose = integrate(Pose2D(), math.pi / 2, math.pi / 2)   # radius 1, turning left
    assert (pose.x, pose.y, pose.yaw) == pytest.approx((1.0, 1.0, math.pi / 2))


def odometry(**kwargs):
    return Odometry(0.001, 0.1, **kwargs)


def test_first_sample_only_sets_the_baseline():
    odom = odometry()
    odom.update(0.0, 5000, -7000, 3.0)
    assert odom.pose == Pose2D() and odom.linear == 0.0


def test_straight_across_a_counter_wrap():
    odom = odometry()
    odom.update(0.0, 32700, 32700, 0.0)
    odom.update(0.5, 32700 + 100 - 65536, 32700 + 100 - 65536, 0.0)
    assert odom.pose.x == pytest.approx(0.1)
    assert odom.linear == pytest.approx(0.2)


@pytest.mark.parametrize('heading', ['robot', 'wheels'])
def test_turning_left_is_positive(heading):
    odom = odometry(heading=heading)
    odom.update(0.0, 0, 0, 0.0)
    odom.update(1.0, -50, 50, 1.0)
    assert odom.pose.yaw == pytest.approx(1.0)
    assert odom.angular == pytest.approx(1.0)
    assert odom.heading_gap == pytest.approx(0.0)


def test_velocity_is_steady_when_packets_arrive_in_bunches():
    odom = odometry()
    speeds = []
    for i in range(60):                            # 30 Hz, delivered in threes
        arrival = (i // 3) * 0.1 + (i % 3) * 0.0005
        odom.update(arrival, round(i * 6.667), round(i * 6.667), 0.0)
        speeds.append(odom.linear)
    assert max(speeds) < 0.4                       # truth is 0.2 m/s
    assert sum(speeds[12:]) / 48 == pytest.approx(0.2, abs=0.05)


def test_mirrored_encoder_is_corrected_by_its_sign():
    odom = odometry(left_sign=-1)
    odom.update(0.0, 0, 0, 0.0)
    odom.update(1.0, -100, 100, 0.0)
    assert (odom.pose.x, odom.pose.yaw) == pytest.approx((0.1, 0.0))


def test_heading_gap_reveals_a_wrong_encoder_sign():
    odom = odometry()
    odom.update(0.0, 0, 0, 0.0)
    odom.update(1.0, -100, 100, 0.0)       # really drove straight
    assert abs(odom.heading_gap) > 1.5


def test_reconnect_does_not_jump():
    odom = odometry()
    odom.update(0.0, 0, 0, 0.0)
    odom.update(1.0, 100, 100, 0.0)
    odom.forget_counters()
    odom.update(9.0, -9000, 4000, 2.0)     # the robot restarted its counters
    assert odom.pose.x == pytest.approx(0.1)
    odom.update(10.0, -8900, 4100, 2.0)
    assert odom.pose.x == pytest.approx(0.2)


def test_reset_keeps_counting_from_here():
    odom = odometry()
    odom.update(0.0, 0, 0, 0.0)
    odom.update(1.0, 100, 100, 0.0)
    odom.reset()
    odom.update(2.0, 150, 150, 0.0)
    assert odom.pose.x == pytest.approx(0.05)


@pytest.mark.parametrize('kwargs', [
    {'metres_per_tick': 0, 'track_width': 0.1},
    {'metres_per_tick': 0.001, 'track_width': -1},
    {'metres_per_tick': 0.001, 'track_width': 0.1, 'heading': 'gps'},
])
def test_bad_configuration(kwargs):
    with pytest.raises(ValueError):
        Odometry(**kwargs)
