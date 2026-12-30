"""The driver core against the simulated robot, through real packets."""
import math
import random

import pytest
from wonder_dash_driver.core import DashCore, DriverConfig, MotionRejected, MotionState
from wonder_dash_driver.fake import FakeDash
from wonder_dash_driver.link import Event, EventKind
from wonder_dash_driver.protocol import ProtocolError, STOP_PACKET

TICK = 0.02


class Rig:
    """A core and a fake robot sharing a simulated clock, ready to move at once."""

    def __init__(self, fake=None, settle_time=0.0, **config):
        self.fake = fake or FakeDash()
        self.core = DashCore(self.fake, DriverConfig(settle_time=settle_time, **config))
        self.now = 100.0
        self.fake.start()
        self.run(0.2)

    def run(self, seconds, each=None):
        end = self.now + seconds
        while self.now < end:
            self.now += TICK
            if each:
                each()
            for event in self.fake.poll(self.now):
                self.core.handle(event)
            self.core.tick(self.now)

    def drive(self, linear, angular, seconds):
        self.run(seconds, lambda: self.core.command_velocity(linear, angular, self.now))

    def finish(self, motion, limit=60.0):
        end = self.now + limit
        while not motion.finished.is_set():
            assert self.now < end, 'motion never ended'
            self.run(TICK)
        self.run(1.0)
        return motion


@pytest.mark.parametrize('encoding', ['packed', 'lin_ang'])
@pytest.mark.parametrize('linear, angular', [
    (0.15, 0.0), (-0.15, 0.0), (0.0, 0.8), (0.0, -0.8), (0.15, 0.6), (0.15, -0.6)])
def test_odometry_follows_the_robot(encoding, linear, angular):
    rig = Rig(drive_encoding=encoding)
    rig.drive(linear, angular, 5.0)
    rig.core.command_velocity(0.0, 0.0, rig.now)
    rig.run(1.5)
    truth, odom = rig.fake.pose, rig.core.odometry
    assert math.hypot(odom.pose.x - truth.x, odom.pose.y - truth.y) < 0.01
    assert odom.turned == pytest.approx(rig.fake.theta, abs=0.02)
    assert odom.distance == pytest.approx(linear * 5, abs=0.02)
    assert odom.turned == pytest.approx(angular * 5, abs=0.1)


def test_odometry_survives_counter_and_heading_wraps():
    rig = Rig(FakeDash(start_theta=32.0))
    rig.fake.wheels = [6.2, 6.2]          # a 16-bit counter wraps at 6.29 m
    rig.run(0.1)
    rig.core.odometry.forget_counters()
    rig.core.reset_pose()
    rig.drive(0.2, 0.5, 6.0)
    assert rig.core.odometry.distance == pytest.approx(1.2, abs=0.05)
    assert rig.core.odometry.turned == pytest.approx(3.0, abs=0.1)


def test_wheel_heading_can_replace_the_robot_heading():
    rig = Rig(heading_source='wheels')
    rig.drive(0.0, 0.5, 4.0)
    assert rig.core.odometry.turned == pytest.approx(2.0, abs=0.1)


def test_limits_scale_both_axes_and_keep_the_arc():
    rig = Rig(max_linear=0.2, max_angular=1.0)
    rig.core.command_velocity(0.8, 2.0, rig.now)
    assert rig.core.commanded == pytest.approx((0.2, 0.5))
    rig.core.command_velocity(0.1, -4.0, rig.now)
    assert rig.core.commanded == pytest.approx((0.025, -1.0))


def test_watchdog_stops_the_robot():
    rig = Rig(cmd_timeout=0.5)
    rig.drive(0.15, 0.0, 1.0)
    rig.run(0.4)
    assert rig.core.moving
    rig.run(0.2)
    assert not rig.core.moving
    assert rig.fake.received[-1] == STOP_PACKET
    rig.run(1.0)
    assert rig.fake.velocity == [0.0, 0.0]


def test_stop_is_repeated_then_quiet():
    rig = Rig()
    rig.drive(0.1, 0.0, 0.5)
    before = len(rig.fake.received)
    rig.core.command_velocity(0.0, 0.0, rig.now)
    rig.run(2.0)
    sent = rig.fake.received[before:]
    assert 3 <= len(sent) <= 10 and set(sent) == {STOP_PACKET}


@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_non_finite_command_stops_the_robot(bad):
    rig = Rig()
    rig.drive(0.1, 0.0, 0.5)
    with pytest.raises(ProtocolError):
        rig.core.command_velocity(bad, 0.0, rig.now)
    assert not rig.core.moving
    assert rig.fake.received[-1] == STOP_PACKET


def test_estop_latches_and_release_does_not_move():
    rig = Rig()
    rig.drive(0.15, 0.0, 0.5)
    rig.core.set_estop(True)
    assert rig.fake.received[-1] == STOP_PACKET
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity == [0.0, 0.0]
    with pytest.raises(MotionRejected, match='emergency'):
        rig.core.start_motion('linear', 0.1, 0, 0, rig.now)
    rig.core.set_estop(False)
    rig.run(2.1)
    assert not rig.core.moving
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity[0] > 0.1


def test_lifting_stops_wheels_and_motions():
    rig = Rig()
    rig.drive(0.15, 0.0, 0.5)
    rig.fake.lifted = True
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity == [0.0, 0.0]
    rig.fake.lifted = False
    rig.run(0.1)
    motion = rig.core.start_motion('linear', 0.5, 0, 0, rig.now)
    rig.run(0.5)
    rig.fake.lifted = True
    rig.finish(motion)
    assert (motion.state, motion.reason) == (MotionState.ABORTED, 'robot is lifted')
    assert rig.fake.velocity == [0.0, 0.0]


@pytest.mark.parametrize('axis, target', [
    ('linear', 0.3), ('linear', -0.3), ('linear', 0.02),
    ('angular', math.pi / 2), ('angular', -math.pi / 2), ('angular', 3 * math.pi)])
def test_motions_reach_the_target(axis, target):
    rig = Rig()
    motion = rig.finish(rig.core.start_motion(axis, target, 0, 0, rig.now))
    assert motion.state is MotionState.SUCCEEDED, motion.reason
    actual = rig.core.odometry.distance if axis == 'linear' else rig.fake.theta
    assert actual == pytest.approx(target, abs=0.015 if axis == 'linear' else 0.08)
    assert rig.fake.velocity == [0.0, 0.0]


@pytest.mark.parametrize('axis, target, allowed', [
    ('angular', math.pi / 2, 0.04), ('angular', -0.5, 0.04), ('linear', 0.5, 0.004)])
@pytest.mark.parametrize('latency', [0.05, 0.15])
def test_a_motion_reports_where_the_robot_came_to_rest(axis, target, allowed, latency):
    rig = Rig(FakeDash(latency=latency))
    motion = rig.core.start_motion(axis, target, 0, 0, rig.now)
    while not motion.finished.is_set():
        rig.run(TICK)
    reported, sent = motion.progress, len(rig.fake.received)
    rig.run(2.0)
    actual = rig.fake.theta if axis == 'angular' else rig.core.odometry.distance
    assert reported == pytest.approx(actual, abs=0.002)
    assert actual == pytest.approx(target, abs=allowed)
    assert 3 <= rig.fake.received[:sent].count(STOP_PACKET) <= 15


def test_coast_time_corrects_a_motion_that_goes_too_far():
    def error(coast_time):
        rig = Rig(FakeDash(latency=0.2), coast_time=coast_time)
        return rig.finish(rig.core.start_motion('angular', 1.5, 0, 0, rig.now)).progress - 1.5
    assert error(0.0) > error(0.1) > error(0.2)


@pytest.mark.parametrize('setup, reason', [
    (lambda f: setattr(f, 'angular_sign', -1), 'wrong way'),
    (lambda f: setattr(f, 'stalled', True), 'stalled'),
    (lambda f: setattr(f, 'silent', True), 'no recent wheel data'),
    (lambda f: f.drop(), 'disconnected')])
def test_a_turn_aborts_when_something_is_wrong(setup, reason):
    rig = Rig()
    motion = rig.core.start_motion('angular', math.pi, 0, 0, rig.now)
    setup(rig.fake)
    rig.finish(motion)
    assert motion.state is MotionState.ABORTED
    assert reason in motion.reason
    assert abs(rig.fake.theta) < 0.6 or reason == 'disconnected'
    assert not rig.core.moving


def test_mirrored_encoder_makes_a_drive_stall_not_run_away():
    rig = Rig(FakeDash(left_tick_sign=-1))
    motion = rig.finish(rig.core.start_motion('linear', 0.3, 0.1, 0, rig.now))
    assert motion.state is MotionState.ABORTED and 'stalled' in motion.reason
    fixed = Rig(FakeDash(left_tick_sign=-1), left_tick_sign=-1)
    motion = fixed.finish(fixed.core.start_motion('linear', 0.3, 0.1, 0, fixed.now))
    assert motion.state is MotionState.SUCCEEDED


def test_motion_timeout():
    rig = Rig()
    motion = rig.finish(rig.core.start_motion('linear', 1.0, 0.1, 2.0, rig.now))
    assert (motion.state, motion.reason) == (MotionState.ABORTED, 'timed out')


def test_cmd_vel_takes_over_from_a_motion():
    rig = Rig()
    motion = rig.core.start_motion('linear', 1.0, 0, 0, rig.now)
    rig.run(0.5)
    rig.core.command_velocity(0.0, 0.0, rig.now)
    assert (motion.state, motion.reason) == (MotionState.ABORTED, 'replaced by cmd_vel')
    rig.run(1.0)
    assert rig.fake.velocity == [0.0, 0.0]


def test_only_one_motion_at_a_time_and_cancel():
    rig = Rig()
    motion = rig.core.start_motion('linear', 1.0, 0, 0, rig.now)
    with pytest.raises(MotionRejected, match='another'):
        rig.core.start_motion('angular', 1.0, 0, 0, rig.now)
    rig.run(0.5)
    rig.core.cancel_motion('client asked')
    assert motion.state is MotionState.CANCELED
    rig.run(1.0)
    assert rig.fake.velocity == [0.0, 0.0]


@pytest.mark.parametrize('args', [
    (math.nan, 0, 0), (1.0, -0.1, 0), (1.0, 0, -1), (1.0, math.inf, 0)])
def test_bad_goals_are_rejected(args):
    rig = Rig()
    with pytest.raises(MotionRejected):
        rig.core.start_motion('linear', *args, rig.now)


def test_reconnect_keeps_the_pose_and_does_not_resume():
    rig = Rig()
    rig.drive(0.15, 0.0, 2.0)
    before = rig.core.odometry.pose.x
    rig.fake.drop()
    rig.run(0.5)
    assert rig.core.dash is None and rig.core.blocked_reason() == 'robot is not connected'
    rig.fake.wheels = [0.0, 0.0]           # the robot rebooted
    rig.fake.start()
    rig.run(1.5)
    assert rig.core.reconnects == 1
    assert not rig.core.moving and rig.fake.velocity == [0.0, 0.0]
    assert rig.core.odometry.pose.x == pytest.approx(before, abs=0.03)


def test_a_new_connection_gets_only_stops_until_it_has_settled():
    rig = Rig(settle_time=3.0)
    for _ in range(2):
        before = len(rig.fake.received)
        rig.run(2.0)                    # no cmd_vel at all
        assert len(rig.fake.received) - before >= 15
        rig.drive(0.15, 0.0, 0.5)
        with pytest.raises(MotionRejected, match='less than 3 s ago'):
            rig.core.start_motion('linear', 0.1, 0, 0, rig.now)
        assert set(rig.fake.received[before:]) == {STOP_PACKET}
        rig.drive(0.15, 0.0, 1.5)       # settled, but still the same stream of commands
        assert rig.fake.velocity == [0.0, 0.0]
        rig.run(2.1)
        rig.drive(0.15, 0.0, 1.0)
        assert rig.fake.velocity[0] > 0.1
        rig.fake.drop()
        rig.run(0.5)
        rig.fake.start()


def reconnect(rig):
    rig.fake.drop()
    rig.drive(0.15, 0.0, 1.0)
    rig.fake.start()


def lift_and_put_down(rig):
    rig.fake.lifted = True
    rig.drive(0.15, 0.0, 1.0)
    rig.fake.lifted = False


def lift_briefly(rig):
    rig.fake.lifted = True
    rig.run(0.06)            # no cmd_vel message arrives during this time
    rig.fake.lifted = False


def drop_briefly(rig):
    rig.fake.drop()
    rig.run(0.06)
    rig.fake.start()


def start_during_a_drop(rig):
    rig.fake.drop()
    rig.run(1.0)
    rig.drive(0.15, 0.0, 0.5)
    rig.fake.start()


def start_during_an_estop(rig):
    rig.core.set_estop(True)
    rig.run(1.0)
    rig.drive(0.15, 0.0, 0.5)
    rig.core.set_estop(False)


def press_estop_briefly(rig):
    rig.core.set_estop(True)
    rig.run(0.06)            # no cmd_vel message arrives during this time
    rig.core.set_estop(False)


@pytest.mark.parametrize('interrupt', [
    reconnect, drop_briefly, start_during_a_drop, lift_and_put_down, lift_briefly,
    start_during_an_estop, press_estop_briefly])
@pytest.mark.parametrize('pause', ['silence', 'zero'])
def test_a_steady_command_stream_does_not_restart_the_robot(interrupt, pause):
    rig = Rig()
    rig.drive(0.15, 0.0, 1.0)
    interrupt(rig)
    rig.drive(0.15, 0.0, 2.0)
    assert not rig.core.moving and rig.fake.velocity == [0.0, 0.0]
    if pause == 'silence':
        rig.run(2.1)
    else:
        rig.core.command_velocity(0.0, 0.0, rig.now)
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity[0] > 0.1


@pytest.mark.parametrize('heard_after', [0.5, 4.0, 100.0])
def test_a_restarted_driver_follows_nothing_before_a_zero(heard_after):
    rig = Rig(settle_time=3.0, wait_for_zero=True)
    for silence in (heard_after, 1.0, 10.0):
        rig.run(silence)
        assert 'send zero' in rig.core.waiting
        rig.drive(0.15, 0.0, 5.0)
        assert not rig.core.moving and rig.fake.velocity == [0.0, 0.0]
    rig.core.command_velocity(0.0, 0.0, rig.now)
    assert not rig.core.waiting
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity[0] > 0.1


def test_a_restarted_driver_accepts_the_zero_while_it_settles():
    rig = Rig(settle_time=3.0, wait_for_zero=True)
    rig.run(1.0)
    rig.core.command_velocity(0.0, 0.0, rig.now)
    rig.run(3.0)
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity[0] > 0.1


@pytest.mark.parametrize('connections', [1, 2])
def test_nothing_drives_on_a_connection_that_the_core_has_not_heard_of(connections):
    rig = Rig()
    rig.drive(0.15, 0.0, 1.0)
    for _ in range(connections):
        rig.fake.drop()
        rig.fake.start()
    before = len(rig.fake.received)
    # The driver hung meanwhile and handles cmd_vel first.
    assert 'not connected' in rig.core.command_velocity(0.1, 0.5, rig.now)
    with pytest.raises(MotionRejected, match='not connected'):
        rig.core.start_motion('linear', 0.1, 0, 0, rig.now)
    rig.drive(0.15, 0.0, 5.0)
    assert set(rig.fake.received[before:]) == {STOP_PACKET}
    rig.run(2.1)
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity[0] > 0.1


def short_silence(rig):
    rig.run(1.5)


def driver_hangs(rig):
    rig.now += 30.0         # cmd_vel is handled first afterwards


def driver_hangs_and_ticks_first(rig):
    rig.now += 30.0
    rig.run(0.1)


def driver_hangs_often(rig):
    for _ in range(10):
        rig.now += 1.0
        rig.run(TICK)


@pytest.mark.parametrize('gap', [
    short_silence, driver_hangs, driver_hangs_and_ticks_first, driver_hangs_often])
def test_a_gap_in_the_command_stream_is_not_a_pause(gap):
    rig = Rig(settle_time=3.0)
    rig.drive(0.15, 0.0, 4.0)
    for _ in range(3):
        assert rig.core.waiting
        gap(rig)
        rig.drive(0.15, 0.0, 1.0)
        assert not rig.core.moving and rig.fake.velocity == [0.0, 0.0]


def test_a_driver_started_by_hand_follows_the_first_command():
    rig = Rig(settle_time=3.0)
    rig.run(4.0)
    assert not rig.core.waiting
    rig.drive(0.15, 0.0, 1.0)
    assert rig.fake.velocity[0] > 0.1


def test_a_lifted_robot_never_gets_a_drive_command():
    rig = Rig()
    rig.fake.lifted = True
    rig.run(1.0)
    before = len(rig.fake.received)
    rig.drive(0.15, 0.0, 1.0)
    assert set(rig.fake.received[before:]) == {STOP_PACKET}
    with pytest.raises(MotionRejected, match='lifted'):
        rig.core.start_motion('linear', 0.1, 0, 0, rig.now)


def test_write_reports_are_not_sensor_packets():
    rig = Rig()
    before = rig.core.dash
    assert rig.core.handle(Event(rig.now, EventKind.WRITTEN, STOP_PACKET, 0.1)) is None
    assert rig.core.bad_packets == 0 and rig.core.dash is before


def test_garbage_packets_are_counted_not_fatal():
    rig = Rig()
    rng = random.Random(1)
    for length in range(60):
        rig.core.handle(Event(rig.now, rng.choice([EventKind.DOT, EventKind.DASH]),
                              rng.randbytes(length)))
    assert rig.core.bad_packets == 59


@pytest.mark.parametrize('config', [
    {'max_linear': 0}, {'cmd_timeout': -1}, {'pause_time': 0.4}, {'pause_time': math.nan},
    {'settle_time': -1},
    {'settle_time': math.nan}, {'coast_time': -0.1},
    {'angular_sign': 0}, {'track_width': math.nan},
    {'drive_encoding': 'nope'}, {'heading_source': 'gps'}])
def test_bad_configuration_is_refused(config):
    with pytest.raises(ValueError):
        DashCore(FakeDash(), DriverConfig(**config))
