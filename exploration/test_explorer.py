"""
Tests for explorer.py. No robot, no Bluetooth, no phone.

Most runs use simulated time and the driver's simulated robot, with bare walls added. One test
replays the sensor data of the real run in data/frontier-run2. None of them shows that a real Dash
behaves the same with this version.
"""
import asyncio
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from types import ModuleType, SimpleNamespace
import urllib.error
import urllib.request

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'exploration'), str(ROOT / 'tools')]

import analyze_exploration  # noqa: E402, I100
import explorer  # noqa: E402, I100
import export  # noqa: E402
from simulate import Clock, Pose, read, turning, WalledDash  # noqa: E402
from wonder_dash_driver import protocol  # noqa: E402
from wonder_dash_driver.ble import BleLink  # noqa: E402
from wonder_dash_driver.fake import FakeDash  # noqa: E402
from wonder_dash_driver.kinematics import Pose2D  # noqa: E402
from wonder_dash_driver.link import Event, EventKind  # noqa: E402

STOP = protocol.STOP_PACKET
RUN = ROOT / 'data' / 'frontier-run2'


class Dash(WalledDash):
    """The simulated robot of simulate.py, with more faults and a list of what it was sent."""

    def __init__(self, clock, heading_deg, room):
        super().__init__(clock, heading_deg, room)
        self.sent, self.back_at, self.offset = [], None, 0.0

    def set_velocity(self, packet):
        self.sent.append((self.clock.now, bytes(packet)))
        self.send(packet)

    def drop(self, back_after=None):
        super().drop()
        self.back_at = self.clock.now + back_after if back_after else None

    def poll(self, now=None):
        if self.back_at and self.clock.now >= self.back_at:
            self.back_at = None
            self.start()
        return super().poll(now)

    def dash_packet(self):
        pose, self.pose = self.pose, Pose2D(self.pose.x + self.offset, self.pose.y, self.pose.yaw)
        packet = super().dash_packet()
        self.pose = pose
        return packet


@pytest.fixture
def simulate(tmp_path, monkeypatch):
    """Prepare, start and finish one run in simulated time."""
    def go(*options, heading=180, floor=1.8, fault=None, at=10.0, stage='exploring', robot=Dash):
        out = tmp_path / str(len(list(tmp_path.iterdir())))
        args = explorer.parse(['--floor', str(floor), '--fake', '--out', str(out), *options])
        clock = Clock()
        monkeypatch.setattr(explorer, 'time', clock)
        dash = robot(clock, heading, floor)
        run = explorer.Explorer(args, dash)
        run.dash, run.seen, run.fault_at = dash, {}, None

        def hook():
            now = run.state['stage']
            run.seen.setdefault(now, clock.now)
            if (fault and run.fault_at is None and now == stage
                    and clock.now - run.seen[now] >= at):
                run.fault_at = clock.now
                fault(run)
            if now == 'ready' and clock.now - run.seen[now] > 2:
                run.start_asked.set()

        clock.hook = hook
        run.run()
        run.files = read(run.recording.folder)
        ends = [e['t'] for e in run.files.events if e['type'] == 'end']
        run.ended_at = ends[0] if ends else clock.now
        return run
    return go


def stands_still(run):
    late = [p for t, p in run.dash.sent if t > run.ended_at + 1e-6 and p != STOP]
    return not late and run.dash.velocity == [0.0, 0.0]


# --- steering ----------------------------------------------------------------

def load(name):
    with open(RUN / name, newline='') as file:
        return list(csv.DictReader(file))


def test_makes_the_decisions_of_the_real_run(tmp_path, monkeypatch):
    """Give this program what the robot reported on 2026-12-26: same goals, same commands."""
    rows = [{k: float(v) for k, v in row.items()} for row in load('program.csv')]
    packets = [{k: float(v) for k, v in row.items()} for row in load('robot.csv')]
    first = next(k for k, p in enumerate(packets) if p['t'] >= 0)
    origin, encoder, clock = packets[first - 1], FakeDash(), Clock()

    def encode(p):
        encoder.pose, encoder.theta = Pose2D(p['x'], p['y'], 0.0), p['heading']
        encoder.wheels = [p[k] * encoder.metres_per_tick for k in ('left_ticks', 'right_ticks')]
        encoder.reflectance = tuple(int(p[k]) for k in ('ir_1', 'ir_2', 'ir_rear'))
        return Event(p['t'], EventKind.DASH, encoder.dash_packet())

    class Replay:
        """Hands over as many packets as the program had received at each decision."""

        connected, detail, sent = True, '', []

        def __init__(self):
            self.row, self.next = 0, first

        def set_velocity(self, packet):
            self.sent.append(packet)

        def poll(self, _now):
            row, last = rows[min(self.row, len(rows) - 1)], self.next - 1
            for k in range(self.next, len(packets)):
                p = packets[k]
                if p['t'] > row['t'] + 0.03:
                    break
                if max(abs(p['x'] - origin['x'] - row['x']), abs(p['y'] - origin['y'] - row['y']),
                       abs(p['heading'] - row['heading'])) < 6e-4:
                    last = k
            out = [encode(p) for p in packets[self.next:last + 1]]
            self.next = last + 1
            return out

    link = Replay()

    def next_row():
        link.row += 1
        clock.now = rows[link.row]['t'] if link.row < len(rows) else clock.now + 0.05

    clock.now, clock.hook, clock.end = rows[0]['t'], next_row, rows[-1]['t'] + 0.01
    monkeypatch.setattr(explorer, 'time', clock)
    options = ['--floor', '1.8', '--out', str(tmp_path), '--seconds', str(clock.end)]
    run = explorer.Explorer(explorer.parse(options), link)
    run.recording = explorer.Recording(tmp_path, run.about())
    run.robot = explorer.Robot(link, run.recording, run.state, run.stop_asked)
    run.track = explorer.Track(run.recording)
    run.robot._take(origin['t'], protocol.decode_dash(encode(origin).data))
    with pytest.raises(explorer.RunEnded, match='time limit'):
        run.explore(0.0)
    run.recording.close()

    files = read_partial(run.recording.folder)
    goals = [tuple(round(v, 3) for v in e['goal']) for e in files['events'] if e['type'] == 'goal']
    assert goals == [(float(g['goal_x']), float(g['goal_y'])) for g in load('goals.csv')]
    assert len(files['decisions']) == len(rows) == 1782
    for mine, real in zip(files['decisions'], rows):
        assert mine['lin'] == real['speed']
        assert mine['ang'] == pytest.approx(real['turn'], abs=2e-3)
        assert (mine['x'], mine['y']) == pytest.approx((real['x'], real['y']), abs=1e-3)
    assert run.grid.covered() == 186


def read_partial(folder):
    return {name: [json.loads(line) for line in open(folder / f'{name}.jsonl')]
            for name in ('events', 'decisions')}


def test_sends_the_same_packets_as_the_real_run():
    """60 counts forward and 47 for turning, whatever scales the driver has now."""
    assert protocol.encode_velocity(explorer.SPEED, explorer.TURN, **explorer.SCALES) \
        == protocol.encode_drive_packed(60, 47)


@pytest.mark.parametrize('goals', ['nearest', 'soonest'])
@pytest.mark.parametrize('start', [-90, 0, 90, 180])
def test_drives_towards_its_goals_from_any_heading(simulate, start, goals):
    run = simulate('--goals', goals, '--start-heading', str(start), heading=40)
    s = run.files.summary
    assert s['reason'] == 'time limit' and s['explored_s'] == pytest.approx(90, abs=0.2)
    assert s['gain'] > 0.85 and s['stop_confirmed'] and stands_still(run)
    assert run.dash.nearest_wall > 0.3
    off = math.radians(run.files.meta['start_heading_deg'] - start)
    assert abs(math.remainder(off, 2 * math.pi)) < math.radians(15)


def test_fake_robot_of_the_program_reaches_its_goals(simulate):
    """The robot of --fake, not the one of simulate.py: its axes and heading must agree."""
    def robot(clock, _heading, _room):
        link = explorer.make_link(explorer.parse(['--floor', '1.8', '--fake']))
        link.clock = clock
        return link
    run = simulate(robot=robot)
    assert run.files.summary['gain'] > 0.85 and run.files.summary['covered_cells'] > 160
    assert {e['why'] for e in run.files.events if e['type'] == 'goal'} == {'no goal', 'reached'}


def test_counting_the_turn_covers_more(simulate):
    near, soon = simulate(), simulate('--goals', 'soonest')
    assert near.files.meta['goal_rule'] == 'nearest'
    assert 191 <= near.files.summary['covered_cells'] <= 281 and 61 <= turning(near.files) <= 70
    assert 301 <= soon.files.summary['covered_cells'] <= 466 and 27 <= turning(soon.files) <= 50


def test_goal_rules():
    """'soonest' prefers a goal ahead to a nearer one behind; at equal turns the nearer wins."""
    ahead, behind, far, close = (0.325, 0.025), (-0.225, 0.025), (0.425, 0.025), (0.075, 0.025)

    def pick(cells, heading, rule):
        grid = explorer.Grid(1.8)
        grid.cells = [[2] * grid.size for _ in range(grid.size)]
        for x, y in cells:
            i, j = grid.cell_of(x, y)
            grid.cells[j][i], grid.cells[j][i + 1] = 1, 0      # a free cell beside an unknown one
        return tuple(round(v, 3) for v in grid.choose_goal(0.0, 0.0, heading, rule))

    for turns in (-2, 0, 2):             # headings add up over a run
        assert pick([ahead, behind], turns * math.pi, 'soonest') == ahead
        assert pick([ahead, behind], (turns + 1) * math.pi, 'soonest') == behind
        assert pick([ahead, behind], turns * math.pi, 'nearest') == behind
    for rule in ('nearest', 'soonest'):
        assert pick([ahead, far], 0.0, rule) == ahead
        assert pick([close, far], 0.0, rule) == far, 'took a goal closer than 0.15 m'


def test_map_follows_the_floor():
    for floor in (1.8, 1.95, 2.13, 3.6, 4.0):
        grid = explorer.Grid(floor)
        assert grid.limit == pytest.approx(floor / 2 - 0.25, abs=1e-3)
        assert 0.0999 <= grid.limit - grid.bound < 0.151
        assert grid.size * explorer.CELL == pytest.approx(2 * grid.bound)
        assert grid.cell_of(0.001, 0.001) == (grid.size // 2, grid.size // 2)


@pytest.mark.parametrize('wrong', [
    '', '--floor 1.5', '--floor 20', '--floor nan', '--floor 2 --seconds 999',
    '--floor 2 --seconds nan', '--floor 2 --seconds 0', '--floor 2 --start-heading inf',
    '--floor 2 --start-heading nan', '--floor 2 --port 70000'])
def test_refuses_wrong_options(wrong):
    with pytest.raises(SystemExit):
        explorer.parse(wrong.split())


class Approached(Dash):
    """Something comes close every 15 s: for 1 s near enough to mark, then to avoid."""

    def look(self):
        self.reflectance = ({0: 80, 1: 150}.get(int(self.clock.now % 15), 5), 5, 0)


def test_marks_and_avoids_what_infrared_sees(simulate):
    run = simulate(robot=Approached)
    avoiding = [d for d in run.files.decisions if d['phase'] == 'AVOID']
    assert avoiding and {(d['lin'], d['ang']) for d in avoiding} == {(-0.08, 0.9)}
    assert any('2' in row for row in run.files.summary['grid'])


# --- what ends a run ---------------------------------------------------------

def stuck(run):
    """Held fast, but the robot does not report it."""
    was, run.dash.stalled = run.dash.dot_packet, True
    run.dash.dot_packet = lambda: was()[:11] + bytes((was()[11] & ~8,)) + was()[12:]


def turn_by_hand(run, degrees):
    dash, angle = run.dash, math.radians(degrees)
    dash.theta += angle
    dash.pose = Pose2D(dash.pose.x, dash.pose.y, dash.pose.yaw + angle)


@pytest.mark.parametrize('fault, reason, within', [
    (lambda run: run.dash.drop(back_after=4.0), 'Bluetooth dropped', 0.2),
    (lambda run: setattr(run.dash, 'lifted', True), 'robot was lifted', 0.2),
    (lambda run: setattr(run.dash, 'offset', 0.15), 'position jumped', 0.2),
    (lambda run: setattr(run.dash, 'stalled', True), 'bump or stall', 0.5),
    (lambda run: turn_by_hand(run, 40), 'knocked', 0.2),
    (stuck, 'stuck', 2.0),
    (lambda run: run.stop_asked.set(), 'stopped by hand', 0.2),
], ids=['drop', 'lifted', 'jump', 'bump', 'knock', 'stuck', 'stop button'])
def test_fault_ends_the_run_and_the_robot_stops(simulate, fault, reason, within):
    run = simulate(fault=fault)
    assert reason in run.files.summary['reason']
    assert run.ended_at - run.fault_at <= within
    assert run.files.summary['stop_confirmed'] is True and stands_still(run)
    assert not run.state['alert']


@pytest.mark.parametrize('fault, reason', [
    (lambda run: run.dash.drop(), 'Bluetooth dropped'),
    (lambda run: setattr(run.dash, 'silent', True), 'no robot packet'),
], ids=['drop for good', 'packets stop for good'])
def test_says_so_when_it_cannot_tell_whether_the_robot_stopped(simulate, fault, reason):
    run = simulate(fault=fault)
    assert reason in run.files.summary['reason']
    assert run.files.summary['stop_confirmed'] is False and 'pick up' in run.state['alert']
    assert not [p for t, p in run.dash.sent if t > run.ended_at + 1e-6 and p != STOP]


def test_limit_stops_a_robot_that_drives_away(simulate, monkeypatch):
    """With the heading counted from the start, as in our first program, it drives off."""
    source = (ROOT / 'exploration' / 'explorer.py').read_text()
    right = 'x, y, heading = 0.0, 0.0, robot.raw[2]\n'
    assert source.count(right) == 1
    wrong = ModuleType('wrong')
    wrong.__file__ = explorer.__file__
    exec(compile(source.replace(right, right.replace('robot.raw[2]', '0.0')), 'wrong', 'exec'),
         wrong.__dict__)
    wrong.RunEnded = explorer.RunEnded
    wrong.__dict__['time'] = SimpleNamespace(monotonic=lambda: explorer.time.monotonic(),
                                             sleep=lambda s: explorer.time.sleep(s))
    monkeypatch.setattr(explorer.Explorer, 'explore', wrong.Explorer.explore)
    run = simulate()
    assert run.files.summary['reason'] == 'left the allowed area' and stands_still(run)
    assert run.files.summary['gain'] < -0.9 and run.dash.nearest_wall > 0.18


def test_a_small_nudge_does_not_end_it(simulate):
    run = simulate(fault=lambda run: turn_by_hand(run, 8))
    assert run.files.summary['reason'] == 'time limit'


def test_full_disk_still_stops_the_robot(simulate):
    def full(*_):
        raise OSError(28, 'No space left on device')

    def fault(run):
        run.recording._files['decisions'].close()
        run.recording._files['decisions'] = SimpleNamespace(write=full, flush=full, close=full)
        run.recording.save = full
    run = simulate(fault=fault)
    assert 'recording failed' in run.state['status'] and 'not saved' in run.state['status']
    assert run.dash.velocity == [0.0, 0.0]
    assert not [t for t, p in run.dash.sent if t > run.fault_at + 0.1 and p != STOP]


def test_drop_while_settling_waits_again(simulate):
    def fault(run):
        run.dash.drop(back_after=4.0)
        run.dash.wheels = [2.0, -1.5]    # the counters may come back different
    run = simulate('--seconds', '5', fault=fault, at=2.3, stage='preparing')
    assert run.files.summary['reason'] == 'time limit'
    assert run.seen['ready'] - run.fault_at > 4 + 3
    assert not [t for t, p in run.dash.sent if p != STOP and t < run.fault_at + 4 + 3]


@pytest.mark.parametrize('fault, stage, at, reason', [
    (lambda run: run.dash.drop(back_after=4.0), 'preparing', 5.0, 'Bluetooth dropped'),
    (lambda run: setattr(run.dash, 'lifted', True), 'ready', 1.0, 'lifted'),
], ids=['drop while turning', 'lifted when ready'])
def test_fault_before_start(simulate, fault, stage, at, reason):
    run = simulate(heading=0, fault=fault, stage=stage, at=at)
    assert reason in run.files.summary['reason'] and run.files.summary['explored_s'] == 0
    assert 'exploring' not in run.seen and stands_still(run)


def test_refuses_a_wrong_start_heading(simulate):
    def fault(run):                      # slowly, so that it does not count as a knock
        was, left = run.dash.poll, [80]

        def poll(now=None):
            if left[0]:
                left[0] -= 1
                run.dash.theta += math.radians(0.6)
            return was(now)
        run.dash.poll = poll
    run = simulate(fault=fault, at=0.0, stage='ready')
    assert 'start heading' in run.files.summary['reason']
    assert run.files.summary['explored_s'] == 0


# --- phone -------------------------------------------------------------------

def attach_phone(turn_deg, stuck_after=math.inf, tracking=3):
    """
    Return a fault that adds a phone with its own axes.

    It sits 1.4 cm ahead of the turning centre, and its camera points 3 degrees to the left.
    """
    turn = complex(math.cos(math.radians(turn_deg)), math.sin(math.radians(turn_deg)))

    def fault(run):
        was, begun, last = run.dash.poll, run.dash.clock.now, [None]

        def poll(now=None):
            out, dash = was(now), run.dash
            if dash.clock.now - begun < stuck_after:
                ahead = 0.014 * complex(math.cos(dash.theta), math.sin(dash.theta))
                spot = (complex(dash.pose.x, dash.pose.y) + ahead) * turn
                last[0] = Pose(spot.real, spot.imag, dash.theta + math.radians(turn_deg + 3))
            run.take_phone(last[0], tracking, int(dash.clock.now * 1e9))
            return out
        run.dash.poll = poll
    return fault


@pytest.mark.parametrize('turn', [0, 47, 179, -120])
def test_finds_the_axes_of_the_phone(simulate, turn):
    run = simulate(fault=attach_phone(turn), at=0.0)
    late = [s for s in run.files.snapshots if s['t'] > run.seen['exploring'] + 15]
    first = next(s for s in run.files.snapshots if s['phone_turn_deg'] is not None)
    assert abs(math.remainder(first['phone_turn_deg'] - turn, 360)) < 5     # from the camera
    assert abs(math.remainder(run.files.summary['phone_turn_deg'] - turn, 360)) < 1.5
    assert len(late) > 100 and max(s['phone_gap_m'] for s in late) < 0.03
    assert max(math.dist(s['phone_placed'], (s['x'], s['y'])) for s in late) < 0.03
    page = json.loads(run.page_state())
    assert len(page['phone_path']) > 100
    assert max(min(math.dist(p, q) for q in page['path']) for p in page['phone_path']) < 0.05


def test_shows_a_phone_that_stops_following(simulate):
    run = simulate(fault=attach_phone(70, stuck_after=40), at=0.0)
    lost, = [e for e in run.files.events if e['type'] == 'phone_lost']
    assert lost['t'] > run.seen['exploring'] + 42 and lost['gap_m'] > 0.12
    assert abs(math.remainder(run.files.summary['phone_turn_deg'] - 70, 360)) < 3


def test_phone_without_tracking_is_not_drawn(simulate):
    run = simulate(fault=attach_phone(70, tracking=1), at=0.0)
    assert run.files.summary['phone_turn_deg'] is None
    assert not json.loads(run.page_state())['phone_path']


def test_phone_does_not_steer(simulate):
    with_phone, without = simulate(fault=attach_phone(123), at=0.0), simulate()
    a, b = ([(d['lin'], d['ang'], d['goal']) for d in run.files.decisions]
            for run in (with_phone, without))
    assert a == b and len(a) > 1700


def test_takes_in_what_the_tag_process_finds(tmp_path, monkeypatch):
    """The tags come from another process. If that fails, the page says so and nothing else."""
    tag = {'tag': 1, 'pixels': 90, 'distance_m': 1.0, 'world': [1.0, 0.0, 0.1]}
    look = {'device_time_ns': 5, 'tracking': 3, 'tags': [tag], 'camera': [0, 0, 0],
            'azimuth': 0.0, 'elevation': 0.0, 'focal': 1500.0, 'width': 1920}
    items = [look, {'error': 'the phone stopped sending'}]
    started, sizes = [], []

    class Context:

        @staticmethod
        def Queue(maxsize):  # noqa: N802
            sizes.append(maxsize)
            return SimpleNamespace(get=lambda: items.pop(0))

        @staticmethod
        def Process(target, args, daemon):  # noqa: N802
            started.append((target, args[:2], daemon))
            return SimpleNamespace(start=lambda: None)

    monkeypatch.setitem(sys.modules, 'tags', SimpleNamespace(watch='watch'))
    monkeypatch.setattr('multiprocessing.get_context', lambda how: Context)
    args = explorer.parse(['--floor', '2', '--phone', '10.0.0.9', '--out', str(tmp_path)])
    args.tags = {'1': {'size_m': 0.1, 'radius_m': 0.1}}
    run = explorer.Explorer(args, FakeDash())
    run.recording = explorer.Recording(tmp_path, run.about())
    run.follow_tags()
    run.recording.close()
    assert started == [('watch', ('10.0.0.9', args.tags), True)] and sizes[0] > 0
    row, = (run.recording.folder / 'tags.jsonl').read_text().splitlines()
    assert json.loads(row)['tags'] == [tag]
    assert run.state['camera_status'].endswith('the phone stopped sending')


@pytest.mark.parametrize('options, complaint', [
    (['--avoid'], '--avoid needs --tags'), (['--tags', 'tags.json'], '--tags needs --phone')])
def test_tags_need_a_phone(capsys, options, complaint):
    with pytest.raises(SystemExit):
        explorer.parse(['--floor', '2', *options])
    assert complaint in capsys.readouterr().err


def test_records_what_the_phone_app_sends(tmp_path, monkeypatch):
    frame = SimpleNamespace(world_tf_device=Pose(1.0, 2.0), tracking=3, device_time_ns=5)
    device = SimpleNamespace(subscribe=lambda streams: None, start=lambda: None,
                             iter=lambda timeout: iter([('video', None), ('ar_pose', frame)]))
    asked = []
    monkeypatch.setitem(sys.modules, 'imuninn', SimpleNamespace(
        connect=lambda address, timeout: asked.append(address) or device))
    args = explorer.parse(['--floor', '2', '--phone', '10.0.0.9', '--out', str(tmp_path)])
    run = explorer.Explorer(args, FakeDash())
    run.recording = explorer.Recording(tmp_path, run.about())
    run.follow_phone()
    run.recording.close()
    row, = (run.recording.folder / 'phone_pose.jsonl').read_text().splitlines()
    assert asked == ['10.0.0.9'] and json.loads(row)['world_tf_device'][1][3] == 2.0
    assert run.state['phone_status'] == 'stopped sending'


# --- recording ---------------------------------------------------------------

def test_recording_is_enough_to_rebuild_the_run(simulate):
    run = simulate(heading=-60)
    files, start = run.files, run.files.meta['started_t']
    samples = [(p['t'], protocol.decode_dash(bytes.fromhex(p['data'])))
               for p in files.packets if p['kind'] == 'dash']
    last = [s for t, s in samples if t < start][-1]
    x = y = rolled = 0.0
    track = {}
    for t, s in samples:
        if t >= start:
            x += math.remainder(s.pose_x - last.pose_x, 4.096)
            y += math.remainder(s.pose_y - last.pose_y, 4.096)
            rolled += (s.left_ticks - last.left_ticks + s.right_ticks - last.right_ticks) / 2
            last, track[t] = s, (x, y)
    times = sorted(track)
    for d in files.decisions[20::20]:
        latest = [t for t in times if t <= d['t'] + 1e-4][-1]
        assert math.dist(track[latest], (d['x'], d['y'])) < 0.002
    assert rolled * run.dash.metres_per_tick == pytest.approx(files.summary['path_m'], rel=0.06)
    source = run.recording.folder / 'source'
    assert {'explorer.py', 'page.html', 'phone_map.py', 'tags.py',
            'wonder_dash_driver/protocol.py'} <= set(files.meta['source_sha256'])
    for name, digest in files.meta['source_sha256'].items():
        assert hashlib.sha256((source / name).read_bytes()).hexdigest() == digest


@pytest.mark.parametrize('with_phone', [True, False])
def test_export_can_be_analysed(simulate, tmp_path, with_phone):
    """From a run to its results with the tools of this repository."""
    run = simulate(fault=attach_phone(70) if with_phone else None, at=0.0)
    export.export(run.recording.folder, tmp_path / 'csv')
    again = analyze_exploration.Run(tmp_path / 'csv')
    found, summary = analyze_exploration.results(again), run.files.summary
    assert found['covered_cells'] == summary['covered_cells']
    assert found['gain'] == pytest.approx(summary['gain'], abs=0.02)
    assert found['path_m'] == pytest.approx(summary['path_m'], rel=0.03)
    assert found['turning_s'] == pytest.approx(turning(run.files), abs=0.1)
    assert len(found['phone']) == (2 if with_phone else 0)
    for part in found['phone']:
        assert abs(math.remainder(part['angle_deg'] - 70, 360)) < 5 and part['gap_most_m'] < 0.05
    analyze_exploration.report(found)
    analyze_exploration.draw(again, tmp_path / 'map.svg')
    assert ('phone' in (tmp_path / 'map.svg').read_text()) == with_phone


def test_recording_holds_no_address(tmp_path):
    recording = explorer.Recording(tmp_path, {'phone': 'at 10.0.0.9'})
    recording.log('events', 1.0, detail='failed: /org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF')
    recording.log('events', 2.0, detail='connected to aa:bb:cc:dd:ee:ff')
    recording.save('summary', {'phone': 'unavailable: 192.168.1.20 refused'})
    recording.close()
    text = ''.join(p.read_text() for p in recording.folder.glob('*.json*'))
    assert text.count('<address>') == 4
    assert not re.search(r'10\.0\.0\.9|192\.168|AA_BB|aa:bb', text)


# --- the real Bluetooth class, the page and signals, in real time ------------

class Bleak:
    """Stands in for bleak and passes everything on to a simulated robot."""

    def __init__(self):
        self.robot = robot = FakeDash(start_theta=math.pi)
        robot.pose, robot.connected = Pose2D(0.0, 0.0, math.pi), True
        self.writes, self.clients = [], []
        outer = self

        class BleakScanner:

            @staticmethod
            async def find_device_by_filter(_match, timeout):
                await asyncio.sleep(0.5)
                return SimpleNamespace(address='AA:BB:CC:DD:EE:FF', name='Dash')

        class BleakClient:

            def __init__(self, _device, disconnected_callback):
                self.on_lost, self.lost, self.notify = disconnected_callback, False, {}

            async def __aenter__(self):
                self.loop = asyncio.get_running_loop()
                outer.clients.append(self)
                return self

            async def __aexit__(self, *_):
                self.lost = True
                self.task.cancel()

            async def write_gatt_char(self, _uuid, packet):
                if self.lost:
                    raise OSError('not connected')
                outer.writes.append((len(outer.clients), bytes(packet)))
                robot.poll()
                robot.send(packet)

            async def start_notify(self, uuid, callback):
                self.notify[uuid] = callback
                if len(self.notify) == 2:
                    self.task = asyncio.ensure_future(self.feed())

            async def feed(self):
                uuids = {EventKind.DOT: protocol.DOT_SENSOR_UUID,
                         EventKind.DASH: protocol.DASH_SENSOR_UUID}
                while not self.lost:
                    for event in robot.poll():
                        if event.data:
                            self.notify[uuids[event.kind]](None, bytearray(event.data))
                    await asyncio.sleep(0.02)

            def drop(self):
                self.lost = True
                self.loop.call_soon_threadsafe(self.on_lost, self)

        self.BleakScanner, self.BleakClient = BleakScanner, BleakClient


def wait(condition, seconds):
    end = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < end, 'timed out waiting'
        time.sleep(0.02)


def test_real_link_drops_while_driving(tmp_path):
    """The run ends, the link comes back, and only stops are sent."""
    bleak = Bleak()
    args = explorer.parse(['--floor', '2', '--out', str(tmp_path)])
    run = explorer.Explorer(args, BleLink(bleak=bleak))
    assert run.press('prepare') == 'ok' and run.press('start').startswith('not now')
    wait(lambda: run.state['stage'] == 'ready', 12)
    assert run.press('start') == 'ok'
    wait(lambda: run.state['x'] or run.state['y'] or run.state['stage'] == 'done', 12)
    bleak.clients[0].drop()
    run.worker.join(12)
    summary = read(run.recording.folder).summary
    assert 'Bluetooth dropped' in summary['reason'] and summary['stop_confirmed'] is True
    after = [packet for session, packet in bleak.writes if session == 2]
    assert after and set(after) == {STOP} and bleak.robot.velocity == [0.0, 0.0]


@pytest.mark.parametrize('how', ['stop button', 'SIGINT', 'SIGTERM', 'SIGHUP'])
def test_whole_program_with_the_page(tmp_path, how):
    program = subprocess.Popen(
        [sys.executable, str(ROOT / 'exploration' / 'explorer.py'), '--floor', '1.8', '--fake',
         '--start-heading', '57', '--port', '0', '--prediction', 'it works'],
        cwd=tmp_path, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        # As if a script had started it in the background. It must listen to SIGINT all the same.
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
    lines = []
    try:
        while not (lines and lines[-1].startswith('open ')):
            lines.append(program.stdout.readline())
            assert lines[-1], lines
        url = lines[-1].split()[1]
        assert url.startswith('http://127.0.0.1:')
        rest = []
        reader = threading.Thread(target=lambda: rest.append(program.stdout.read()))
        reader.start()

        def get(path):
            return urllib.request.urlopen(url + path, timeout=3).read().decode()

        def press(button, header='1'):
            request = urllib.request.Request(f'{url}/{button}', data=b'', method='POST',
                                             headers={'X-Explorer': header})
            return urllib.request.urlopen(request, timeout=3).read().decode()

        def stage():
            return json.loads(get('/state'))['stage']

        assert 'Dash explorer' in get('/')
        for forbidden in (lambda: get('/prepare'), lambda: press('prepare', 'no')):
            with pytest.raises(urllib.error.HTTPError):
                forbidden()              # another web site must not be able to start the robot
        assert stage() == 'idle' and press('start').startswith('not now')
        assert press('prepare') == 'ok'
        wait(lambda: stage() == 'ready', 12)
        assert press('start') == 'ok'
        wait(lambda: stage() == 'exploring', 3)
        time.sleep(1.0)
        if how == 'stop button':
            press('stop')
            wait(lambda: stage() == 'done', 5)
            program.send_signal(signal.SIGTERM)
        else:
            program.send_signal(getattr(signal, how))
        assert program.wait(10) == 0
        reader.join(3)
        assert 'ended: stopped by hand' in rest[0]
    finally:
        program.kill()
        program.stdout.close()
    folder, = (tmp_path / 'runs').iterdir()
    files = read(folder)
    assert files.summary['stop_confirmed'] is True and files.summary['recording_failed'] is None
    assert files.meta['robot'] == 'simulated' and files.meta['prediction'] == 'it works'


def test_says_so_when_the_port_is_taken(tmp_path):
    with socket.socket() as other:
        other.bind(('127.0.0.1', 0))
        other.listen()
        program = subprocess.run(
            [sys.executable, str(ROOT / 'exploration' / 'explorer.py'), '--floor', '1.8', '--fake',
             '--port', str(other.getsockname()[1])],
            cwd=tmp_path, capture_output=True, text=True, timeout=20)
    assert program.returncode == 1 and 'choose another --port' in program.stderr
    assert 'Traceback' not in program.stderr and not list(tmp_path.iterdir())
