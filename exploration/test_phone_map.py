"""Tests for phone_map.py and for driving around tagged obstacles. No phone, no OpenCV."""
import cmath
import csv
import math
from pathlib import Path
import random
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'exploration'))

import explorer  # noqa: E402, I100
from phone_map import AxesFit, hides, Sight, TagMap, View  # noqa: E402
import simulate  # noqa: E402

TAGS = {'1': {'size_m': 0.10, 'radius_m': 0.12}, '2': {'size_m': 0.10, 'radius_m': 0.08}}


# --- how the phone's world lies against the robot's map ----------------------

class Drive:
    """A robot that turns, then drives in bends, with a phone on it. All readings are noisy."""

    def __init__(self, turn, mount=0.03 - 0.02j, yaw=4, noise=0.004):
        self.turn, self.mount, self.yaw = math.radians(turn), mount, math.radians(yaw)
        self.random, self.noise, self.offset = random.Random(3), noise, 5 - 7j

    def __iter__(self):
        here, heading = 0j, math.pi
        for k in range(600):
            heading += 0.03 if k < 60 or k % 100 < 25 else 0.0
            here += 0.0 if k < 60 or k % 100 < 25 else 0.008 * cmath.exp(1j * heading)
            wrong = complex(self.random.gauss(0, self.noise), self.random.gauss(0, self.noise))
            yield k * 0.1, here, heading, self.place(here, heading) + wrong, self.azimuth(heading)

    def place(self, here, heading):
        spot = here + self.mount * cmath.exp(1j * heading)
        return self.offset + cmath.exp(1j * self.turn) * spot

    def azimuth(self, heading):
        return heading + self.turn + self.yaw


@pytest.mark.parametrize('turn', [0, 47, 179, -120])
def test_fit_finds_angle_place_and_camera(turn):
    fit, gaps = AxesFit(), []
    for reading in Drive(turn):
        gaps.append(fit.add(*reading))
    assert abs(math.remainder(math.degrees(cmath.phase(fit.turn)) - turn, 360)) < 0.5
    assert abs(fit.mount - (0.03 - 0.02j)) < 0.004
    assert math.degrees(fit.camera_yaw) == pytest.approx(4, abs=0.5)
    assert max(gaps[200:]) < 0.03 and fit.lost is None


def test_fit_starts_from_the_direction_of_the_camera():
    """Before the robot has driven anywhere, the angle is right to the yaw of the camera."""
    drive, fit = Drive(100), AxesFit()
    for reading, _ in zip(drive, range(50)):
        fit.add(*reading)
    assert not fit.ready
    assert math.degrees(cmath.phase(fit.turn)) == pytest.approx(100, abs=6)


@pytest.mark.parametrize('jump, lost', [(0.5, True), (0.05, False)])
def test_fit_notices_a_phone_that_jumps(jump, lost):
    fit = AxesFit()
    for t, here, heading, phone, azimuth in Drive(30):
        fit.add(t, here, heading, phone + (jump if t > 30 else 0), azimuth)
    assert bool(fit.lost) == lost
    if lost:
        assert 32 < fit.lost < 33
        assert math.degrees(cmath.phase(fit.turn)) == pytest.approx(30, abs=1)


def test_short_jumps_are_forgiven():
    fit = AxesFit()
    for t, here, heading, phone, azimuth in Drive(30):
        fit.add(t, here, heading, phone + (0.5 if t > 30 and t % 10 < 1.5 else 0), azimuth)
    assert fit.lost is None and abs(fit.mount - (0.03 - 0.02j)) < 0.004


def test_fit_on_the_recorded_run():
    """In the real run of 2026-12-26 robot and phone agree to a few centimetres."""
    def load(name):
        with open(ROOT / 'data' / 'frontier-run2' / name, newline='') as file:
            return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file)]
    robot, fit, gaps, k = load('robot.csv'), AxesFit(), [], 0
    zero = next(r for r in robot if r['t'] >= 0)
    for p in load('phone.csv')[::6]:
        while k + 1 < len(robot) and robot[k + 1]['t'] <= p['t']:
            k += 1
        here = complex(robot[k]['x'] - zero['x'], robot[k]['y'] - zero['y'])
        gaps.append(fit.add(p['t'], here, robot[k]['heading'], complex(p['x'], p['y']),
                            math.atan2(p['camera_y'], p['camera_x'])))
    late = sorted(g for g in gaps[len(gaps) // 3:] if g is not None)
    assert fit.lost is None and late[len(late) // 2] < 0.025 and late[-1] < 0.08
    assert abs(fit.mount) < 0.03 and abs(math.degrees(fit.camera_yaw)) < 6


# --- tags and the field of view ----------------------------------------------

def test_a_tag_needs_three_sightings_that_agree():
    tags = TagMap(TAGS)
    assert tags.add(1, 1 + 1j) is None and tags.add(1, 1.3 + 1j) is None
    assert tags.add(1, 1.31 + 1j) is None and not tags.place
    assert tags.add(1, 1.32 + 1j) == 'new' and tags.place[1] == 1.31 + 1j
    assert tags.add(7, 0j) is None and list(tags.place) == [1]      # 7 is not one of ours


def test_a_tag_that_turns_up_elsewhere_is_reported():
    tags = TagMap(TAGS)
    said = [tags.add(1, place) for place in [1 + 0j] * 20 + [1.5 + 0j] * 3]
    assert said == [None, None, 'new'] + [None] * 19 + ['moved']
    assert tags.place[1] == 1.5 and tags.moved[1] == pytest.approx(0.5)


def test_view_says_what_the_camera_can_have_seen():
    view = View(1500, 1920, 0.10)
    assert view.reach(0) == pytest.approx(3.75)               # 40 pixels wide
    assert view.reach(0.4) == pytest.approx(0.9) == view.reach(-0.4)
    assert view.sees(0j, 0, 1 + 0j, 0) and not view.sees(0j, 0, -1 + 0j, 0)
    assert view.sees(0j, 0, cmath.rect(1, 0.49), 0) and not view.sees(0j, 0, 1 + 1j, 0)
    assert view.sees(0j, math.pi / 4, 1 + 1j, 0)
    assert not view.sees(0j, 0, 2 + 0j, 0.4) and not view.sees(0j, 0, 0.5 + 0j, math.inf)
    assert not view.sees(0j, 0, 0.05 + 0j, 0)                 # too near: it fills the picture


def test_an_obstacle_hides_what_stands_behind_it():
    box = (1.0, 0.0, 0.1, 1)
    assert hides(0j, 2 + 0j, box) and not hides(0j, 2 + 1j, box) and not hides(0j, 0.5 + 0j, box)
    assert not hides(0j, 0.95 + 0j, box)                      # its own front
    view = View(1500, 1920, 0.10)
    assert view.sees(0j, 0, 2 + 0j, 0) and not view.sees(0j, 0, 2 + 0j, 0, [box])


def look(t, tags=(), tracking=3, azimuth=0.0, camera=(0.0, 0.0, 0.2)):
    return {'device_time_ns': int(t * 1e9), 'tracking': tracking, 'focal': 1500.0, 'width': 1920,
            'camera': camera, 'azimuth': azimuth, 'tags': list(tags)}


def seen_tag(number, x, y, pixels=100):
    return {'tag': number, 'pixels': pixels, 'distance_m': 1.0, 'world': [x, y, 0.1]}


def start(angle=0.0):
    """Return a Sight of a robot that stands still, its phone's world turned by an angle."""
    sight = Sight(TAGS, 0.6, 0.05)
    for k in range(60):
        sight.robot(0.0, 0.0, 0.0)
        assert sight.phone(k / 60, (3.0, 4.0), angle, 3) == []
    return sight


def test_sight_puts_tags_and_view_on_the_map():
    sight = start(math.pi / 2)
    events = [sight.look(look(1.0, [seen_tag(1, 3.0, 4.5)], azimuth=math.pi / 2,
                              camera=(3.0, 4.0, 0.2))) for _ in range(3)]
    assert events == [[], [], [{'type': 'tag_new', 'tag': 1}]]
    (x, y, radius, number), = sight.discs()      # half a metre ahead of the robot
    assert (x, y) == (pytest.approx(0.5, abs=0.01), pytest.approx(0, abs=0.01))
    assert (radius, number) == (0.12, 1)
    rows = sight.rows()
    assert len(rows) == 24 and rows[12][20] == '1' and rows[12][4] == '0' and rows[20][12] == '0'
    assert 0.1 < sight.share() < 0.3 and sight.report()['phone_turn_deg'] == pytest.approx(90)


@pytest.mark.parametrize('why', ['no tracking', 'small', 'foreign'])
def test_sight_ignores_doubtful_sightings(why):
    sight = start()
    tag = seen_tag(9 if why == 'foreign' else 1, 3.5, 4.0, 30 if why == 'small' else 100)
    for _ in range(5):
        sight.look(look(1.0, [tag], tracking=2 if why == 'no tracking' else 3,
                        camera=(3.0, 4.0, 0.2)))
    assert sight.discs() == [] and (sight.share() > 0) == (why != 'no tracking')


def test_sight_counts_nothing_as_looked_at_while_turning_fast():
    sight = Sight(TAGS, 0.6, 0.05)
    for k in range(60):
        sight.robot(0.0, 0.0, 6.0 * k / 60)
        sight.phone(k / 60, (0.0, 0.0), 6.0 * k / 60, 3)
    assert sight.turning(1.0) == pytest.approx(6, abs=0.1) and sight.turning(9.0) == math.inf
    sight.look(look(1.0))
    assert sight.share() == 0


def test_tags_stay_where_they_were_when_the_phone_is_lost():
    drive, sight, events = Drive(30, noise=0.0), Sight(TAGS, 0.6, 0.05), []
    tag = drive.place(0.4 + 0.2j - drive.mount, 0.0)         # 0.4 ahead and 0.2 left of the start
    for t, here, heading, phone, azimuth in drive:
        sight.robot(here.real, here.imag, heading)
        if t < 30:
            sight.look(look(t, [seen_tag(2, tag.real, tag.imag)], azimuth=azimuth,
                            camera=(phone.real, phone.imag, 0.2)))
        jump = 2.0 if t > 30 else 0.0
        events += sight.phone(t, (phone.real + jump, phone.imag), azimuth, 3)
    assert [e['type'] for e in events] == ['phone_lost'] and sight.report()['phone_lost'] is True
    (x, y, _, number), = sight.discs()
    assert (x, y) == (pytest.approx(0.4, abs=0.02), pytest.approx(0.2, abs=0.02)) and number == 2
    assert sight.look(look(61.0, [seen_tag(1, 0, 0)] * 3)) == [] and len(sight.discs()) == 1


# --- driving around obstacles ------------------------------------------------

def test_a_way_must_keep_its_distance():
    grid = explorer.Grid(2.0)
    assert grid.clear((-0.5, 0.0), (0.5, 0.0))
    grid.discs = [(0.0, 0.2, 0.1, 1)]
    assert not grid.clear((-0.5, 0.0), (0.5, 0.0)) and grid.clear((-0.5, -0.1), (0.5, -0.1))
    assert not grid.clear((-0.5, -0.05), (0.5, -0.05))
    assert grid.clear((0.0, 0.0), (0.0, -0.4))           # too near already: it may leave
    assert not grid.clear((0.0, 0.0), (0.0, 0.1))        # but not come nearer


def distance(way, disc):
    points = [complex(*p) for p in way]
    return min(abs(a + (b - a) * k / 50 - complex(*disc[:2]))
               for a, b in zip(points, points[1:]) for k in range(51))


@pytest.mark.parametrize('rule', ['nearest', 'soonest'])
def test_drives_around_an_obstacle(rule):
    grid = explorer.Grid(2.0)
    for row in grid.cells:                               # all covered but one corner
        row[:] = [1] * grid.size
    grid.cells[grid.size - 1][grid.size - 1] = 0
    grid.discs = [(0.2, 0.25, 0.12, 1)]
    way = grid.choose_way(-0.2, -0.2, 0.0, rule)
    assert len(way) in (2, 3) and math.dist(way[-1], (0.6, 0.6)) < 0.1
    assert distance([(-0.2, -0.2), *way], grid.discs[0]) > 0.12 + explorer.CLEARANCE - 0.01
    length = sum(math.dist(a, b) for a, b in zip([(-0.2, -0.2), *way], way))
    assert length < 1.4                                  # straight it would be 1.1


def test_choosing_a_way_takes_little_time(monkeypatch):
    """The robot keeps driving meanwhile. Count the work, as computers differ in speed."""
    choose, grid, work = random.Random(1), explorer.Grid(4.0), [0]
    for _ in range(60):
        grid.mark(choose.uniform(-1.6, 1.6), choose.uniform(-1.6, 1.6), 1, reach=2)
    grid.discs = [(choose.uniform(-1.6, 1.6), choose.uniform(-1.6, 1.6), 0.12, k)
                  for k in range(32)]
    grid.discs = [disc for disc in grid.discs if math.hypot(*disc[:2]) > 0.35]
    real = explorer.distance_to_line

    def count(*args):
        work[0] += 1
        return real(*args)
    monkeypatch.setattr(explorer, 'distance_to_line', count)
    way = grid.choose_way(0.0, 0.0, 0.0, 'soonest')
    assert way and work[0] < 40000


def test_gives_up_only_when_every_goal_is_shut_in():
    grid = explorer.Grid(2.0)
    grid.mark(0.0, 0.0, 1, reach=2)
    assert grid.choose_way(0.0, 0.0, 0.0, 'nearest')
    ring = [cmath.rect(0.3, k * math.pi / 4) for k in range(8)]
    grid.discs = [(p.real, p.imag, 0.12, k) for k, p in enumerate(ring)]
    way = grid.choose_way(0.0, 0.0, 0.0, 'nearest')
    assert way == [] or math.hypot(*way[-1]) < 0.15


def test_without_obstacles_both_ways_of_choosing_agree():
    choose, grid = random.Random(4), explorer.Grid(2.0)
    for _ in range(60):
        x, y = choose.uniform(-0.5, 0.5), choose.uniform(-0.5, 0.5)
        heading = choose.uniform(-3, 3)
        grid.mark(x, y, 1, reach=2)
        for rule in ('nearest', 'soonest'):
            goal = grid.choose_goal(x, y, heading, rule)
            if goal:
                assert grid.choose_way(x, y, heading, rule) == [goal]


CASES = [(3, 'nearest', 180, 0.3, 1), (3, 'soonest', 171, 0.5, 8), (1, 'nearest', 187, 0.2, 5)]


@pytest.mark.parametrize('boxes, rule, heading, latency, seed', CASES)
def test_simulated_robot_drives_around_boxes(boxes, rule, heading, latency, seed):
    cells, touched, path, reason, sight = simulate.with_boxes(
        (boxes, True, rule, 2.0, heading, latency, seed))
    assert touched is None and reason in ('time limit', 'no frontier left')
    assert cells > 100 and path > 1.0 and sight['tags'] and sight['share_looked_at'] > 0.8


def test_without_avoid_tags_do_not_steer():
    """Boxes are drawn, but the robot drives into them as before."""
    runs = [simulate.with_boxes((3, False, 'nearest', 2.0, 180, 0.3, seed)) for seed in range(4)]
    hit = [run for run in runs if run[1] is not None]
    assert hit and all('bump or stall' in run[3] or 'stuck' in run[3] for run in hit)
    assert all(run[4]['tags'] for run in hit)


@pytest.fixture
def drive_among(tmp_path, monkeypatch):
    """Carry out one run among given boxes. Return the program and its recording."""
    def go(boxes, avoid=False, discs=None, left=None, faulty=None, wait=0.0, facing=180.0):
        clock = simulate.Clock()
        monkeypatch.setattr(explorer, 'time', clock)
        dash = simulate.TaggedRoom(clock, facing, 2.0, 0.3, boxes)
        args = explorer.parse(['--floor', '2', '--fake', '--out', str(tmp_path)])
        args.tags, args.avoid = dash.tags, avoid
        run = dash.run = explorer.Explorer(args, dash)
        if left:                             # the part of the map that is not covered yet
            size, cell = run.grid.size, explorer.CELL
            run.grid.cells = [[int(not left((i + .5) * cell - run.grid.bound,
                                            (j + .5) * cell - run.grid.bound))
                               for i in range(size)] for j in range(size)]
        if discs:
            run.sight.discs = lambda: discs(run)
        if faulty:                           # takes the place of the phone
            whole = dash.play_phone
            dash.play_phone = lambda here: faulty(run, clock.now - 1000, lambda: whole(here))
        ready = []

        def press_start():
            if run.state['stage'] == 'ready':
                ready.append(clock.now)
                if clock.now - ready[0] >= wait:
                    run.start_asked.set()
        clock.hook = press_start
        run.run()
        return run, simulate.read(run.recording.folder)
    return go


def test_drives_from_bend_to_bend(drive_among):
    """Only the floor behind a row of boxes is left. The way there leads around its end."""
    run, files = drive_among([(0.3, y, 0.12) for y in (-0.6, -0.35, -0.1, 0.15)], avoid=True,
                             left=lambda x, y: x > 0.5 and y < 0.1)
    goals = [e for e in files.events if e['type'] == 'goal']
    after = [b['why'] for a, b in zip(goals, goals[1:]) if 'by_way_of' in a]
    assert run.robot.link.touched is None and files.summary['covered_cells'] > 600
    assert 'reached' in after and 'took over 25 s' not in after


def test_turns_away_when_an_obstacle_is_found_on_the_way(drive_among):
    """The tag is seen only when the robot is already driving towards it."""
    found = []

    def discs(run):
        state = run.state
        if not found and state['phase'].startswith('GO') and state['goal'] \
                and math.dist(state['goal'], (state['x'], state['y'])) > 0.12:
            way = cmath.rect(0.3, state['heading'])
            found.append((state['x'] + way.real, state['y'] + way.imag, 0.12, 1))
        return found

    run, files = drive_among([(0.9, 0.9, 0.1)], avoid=True, discs=discs)
    x, y, radius, _ = found[0]
    assert min(math.dist((d['x'], d['y']), (x, y)) for d in files.decisions) > radius + 0.1


def test_the_end_says_what_a_bump_interrupted(drive_among):
    boxes = [(0.4, 0.0, 0.2), (-0.4, 0.0, 0.2), (0.0, 0.4, 0.2), (0.0, -0.4, 0.2)]
    _, files = drive_among(boxes)
    end, = [e for e in files.events if e['type'] == 'end']
    assert 'bump or stall' in end['reason'] and end['doing'] == 'driving'
    assert 0.15 < math.hypot(end['x'], end['y']) < 0.4 and len(end['infrared']) == 3


def test_summary_is_made_while_no_picture_comes_in(drive_among, monkeypatch):
    """Tags are added by another thread. Reading them at the same moment could fail."""
    locked, report = [], Sight.report
    explorers = []
    make = explorer.Explorer.__init__

    def remember(self, *args):
        make(self, *args)
        explorers.append(self)
    monkeypatch.setattr(explorer.Explorer, '__init__', remember)
    monkeypatch.setattr(Sight, 'report', lambda self: (
        locked.append(explorers[0].lock.locked()), report(self))[1])
    run, _ = drive_among([(0.5, 0.5, 0.12)])
    assert locked == [True] and run.state['stage'] == 'done'


# --- a camera that fails -----------------------------------------------------

BOXES = [(0.45, 0.3, 0.12), (-0.4, 0.4, 0.12), (0.3, -0.5, 0.12)]


def only(stream):
    """Return a phone of which only the 'pictures' or the 'positions' arrive after 30 s."""
    def faulty(run, t, whole):
        name = {'pictures': 'take_phone', 'positions': 'take_look'}[stream]
        if t > 30:
            setattr(run, name, lambda *args: None)
        whole()
    return faulty


def silent(run, t, whole):
    if t <= 30:
        whole()


def without_tracking(run, t, whole):
    real = type(run).take_phone
    run.take_phone = lambda pose, tracking, ns: real(run, pose, 3 if t <= 30 else 2, ns)
    whole()


def lagging(run, t, whole):
    """Let the search fall behind: pictures arrive, but older and older ones."""
    real = type(run).take_look
    late = int(max(0.0, t - 30) * 1e9)
    run.take_look = lambda look: real(
        run, dict(look, device_time_ns=look['device_time_ns'] - late))
    whole()


def jumping(run, t, whole):
    real = type(run).take_phone
    jump = 0.5 if t > 30 else 0.0
    run.take_phone = lambda pose, tracking, ns: real(
        run, simulate.Pose(pose[0, 3] + jump, pose[1, 3], math.atan2(-pose[1, 2], -pose[0, 2])),
        tracking, ns)
    whole()


@pytest.mark.parametrize('faulty, seconds, reason', [
    (silent, 1.2, 'no position from the phone'), (only('pictures'), 1.2, 'no position'),
    (only('positions'), 1.3, 'no picture searched'), (without_tracking, 1.2, 'no position'),
    (lagging, 2.3, 'no picture searched'), (jumping, 2.3, 'the phone contradicts the wheels')],
    ids=['silent', 'no positions', 'no pictures', 'no tracking', 'lagging', 'jumping'])
def test_avoid_ends_when_the_camera_fails(drive_among, faulty, seconds, reason):
    run, files = drive_among(BOXES, avoid=True, faulty=faulty)
    end, = [e for e in files.events if e['type'] == 'end']
    assert end['reason'].startswith(reason) and 30 < end['t'] - 1000 < 30 + seconds + 0.2
    assert run.robot.link.touched is None and files.summary['stop_confirmed'] is True


def test_avoid_does_not_move_before_the_camera_works(drive_among):
    run, files = drive_among(BOXES, avoid=True, faulty=lambda *_: None)
    end, = [e for e in files.events if e['type'] == 'end']
    assert end['reason'].startswith('no position from the phone') and end['t'] - 1000 > 20
    assert not [c for c in files.commands if c['lin'] or c['ang']] and 'started' not in files.meta


def test_avoid_waits_for_a_camera_that_starts_late(drive_among):
    seen = []

    def late(run, t, whole):
        seen.append(run.state['status'])
        if t > 12:
            whole()
    run, files = drive_among(BOXES, avoid=True, faulty=late)
    assert files.summary['reason'] == 'time limit' and run.robot.link.touched is None
    assert any(s.startswith('waiting for the camera: no position') for s in seen)


def test_avoid_ends_when_the_camera_fails_in_the_first_turn(drive_among):
    begun = []

    def fails(run, t, whole):
        if run.state['status'].startswith('turning') and run.robot.doing != 'standing':
            begun.append(t)
        if not begun:
            whole()
    run, files = drive_among(BOXES, avoid=True, faulty=fails, facing=0.0)
    end, = [e for e in files.events if e['type'] == 'end']
    assert 'for 1 s' in end['reason'] and end['t'] - 1000 < begun[0] + 1.3
    assert end['doing'] == 'turning on the spot' and files.decisions == []


def test_avoid_does_not_start_when_the_camera_fails_before(drive_among):
    """It fails while the robot stands ready and waits for the button."""
    gone = []

    def fails(run, t, whole):
        if run.state['stage'] == 'ready':
            gone.append(t)
        if not gone:
            whole()
    run, files = drive_among(BOXES, avoid=True, faulty=fails, wait=5.0)
    assert files.summary['reason'].startswith('no position') and 'started' in files.meta
    assert files.decisions == [] and files.summary['path_m'] == 0


def test_without_avoid_the_camera_may_fail(drive_among):
    """Tags are only drawn then. The robot steers as it would without a phone."""
    _, files = drive_among([(0.9, 0.9, 0.1)], faulty=silent)
    assert files.summary['reason'] == 'time limit'
