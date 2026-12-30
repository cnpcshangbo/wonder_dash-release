#!/usr/bin/env python3
"""
Compare the two rules for choosing a goal, in simulated time. No robot, no waiting.

    python3 exploration/simulate.py               # 80 runs of 90 s for each rule
    python3 exploration/simulate.py --runs 10
    python3 exploration/simulate.py --boxes 3     # tagged boxes, with and without --avoid

It runs explorer.py itself on the driver's simulated robot, on a clear square floor with bare
walls. The runs differ in start heading (165 to 195 degrees) and in how late the robot reacts to a
command (0.1 to 0.5 s). There is no wheel slip and no error in the odometry.

With --boxes, boxes with a tag on each side stand on the floor, and infrared sees none of them. The
simulated phone sees tags in front of it, a few centimetres wrong, and none that are hidden, too
far away or smeared by turning. In the first turn its world slips by up to 5 cm and 5 degrees, as
in the run of 2026-12-26. When the robot touches a box, it stalls and reports a bump.
"""
import argparse
import cmath
import contextlib
import io
import json
import math
from multiprocessing import Pool
from pathlib import Path
import random
from statistics import median
import sys
import tempfile
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))

import explorer  # noqa: E402, I100
from phone_map import View  # noqa: E402
from wonder_dash_driver.fake import FakeDash  # noqa: E402
from wonder_dash_driver.kinematics import Pose2D  # noqa: E402


class Clock:
    """Takes the place of ``time``. ``hook`` runs at every sleep and plays people and faults."""

    def __init__(self):
        self.now, self.hook = 1000.0, lambda: None

    def monotonic(self):
        return self.now

    time = monotonic

    def sleep(self, seconds):
        self.now += seconds
        self.hook()


class WalledDash(FakeDash):
    """The driver's simulated robot in the middle of a square room, on simulated time."""

    def __init__(self, clock, heading_deg=180.0, room=1.8, latency=0.3):
        super().__init__(start_theta=math.radians(heading_deg), latency=latency)
        self.clock, self.room, self.nearest_wall = clock, room, math.inf
        self.middle = Pose2D(0.7, -0.4)      # its position is not zero, as after earlier driving
        self.pose = Pose2D(self.middle.x, self.middle.y, self.theta)

    def poll(self, now=None):
        self.look()
        return super().poll(self.clock.now)

    def look(self):
        """Set the front infrared sensors by the distance to the wall ahead."""
        x, y = self.pose.x - self.middle.x, self.pose.y - self.middle.y
        way = math.cos(self.theta), math.sin(self.theta)
        nose = x + 0.085 * way[0], y + 0.085 * way[1]
        ahead = min((math.copysign(self.room / 2, w) - a) / w
                    for a, w in zip(nose, way) if abs(w) > 1e-6)
        seen = min(255, round(5000 / max(1.0, 100 * ahead) ** 2))
        self.reflectance = (seen, seen, 0)
        self.nearest_wall = min(self.nearest_wall, self.room / 2 - max(abs(x), abs(y)))


class Pose:
    """As much of a 4 x 4 array as explorer.py uses: a place, and a camera that looks along -z."""

    def __init__(self, x, y, azimuth=0.0):
        way = math.cos(azimuth), math.sin(azimuth)
        self.rows = [[1.0, 0.0, -way[0], x], [0.0, 1.0, -way[1], y], [0.0, 0.0, 0.0, 0.1],
                     [0, 0, 0, 1.0]]

    def __getitem__(self, key):
        return self.rows[key[0]][key[1]]

    def __iter__(self):
        return iter(self.rows)


class TaggedRoom(WalledDash):
    """
    The same room with square boxes that infrared does not see, and a phone that sees their tags.

    A box is (x, y, side) and carries tag number 4 k + side number, for the k-th box.
    """

    BODY, TAG, SHIFT = 0.09, 0.10, math.radians(4)     # m, m, camera to the left of ahead

    def __init__(self, clock, heading_deg=180.0, room=1.8, latency=0.3, boxes=(), seed=0):
        super().__init__(clock, heading_deg, room, latency)
        self.boxes, self.random, self.run = boxes, random.Random(seed), None
        self.turn, self.offset = self.random.uniform(-3, 3), complex(4.0, -2.0)
        angle, way = self.random.uniform(-.09, .09), self.random.uniform(-3, 3)
        self.slip = angle, cmath.rect(self.random.uniform(0, 0.05), way)
        self.touched, self.next_pose, self.next_look, self.old = None, 0.0, 0.0, self.theta
        self.tags = {str(4 * k + side): {'size_m': self.TAG, 'radius_m': box[2] / 2 + 0.02}
                     for k, box in enumerate(boxes) for side in range(4)}

    def poll(self, now=None):
        events = super().poll(now)
        here = complex(self.pose.x - self.middle.x, self.pose.y - self.middle.y)
        for x, y, side in self.boxes:
            aside = max(abs(here.real - x) - side / 2, 0), max(abs(here.imag - y) - side / 2, 0)
            if math.hypot(*aside) < self.BODY and self.touched is None:
                self.touched, self.stalled = self.clock.now, True
        if self.run and self.run.args.tags:
            self.play_phone(here)
        return events

    def to_world(self, point):
        return self.offset + point * cmath.exp(1j * self.turn)

    def play_phone(self, here):
        now, noise = self.clock.now, self.random.gauss
        if now < self.next_pose:
            return
        if self.slip and self.run.sight.looks > 20:      # about 4 s after the start
            self.turn, self.offset = self.turn + self.slip[0], self.offset + self.slip[1]
            self.slip = None
        turning = (self.theta - self.old) / max(1e-3, now - self.next_pose + 0.05)
        self.next_pose, self.old = now + 0.05, self.theta
        camera = here + 0.02 * cmath.exp(1j * self.theta)
        azimuth = self.theta + self.SHIFT
        spot = self.to_world(camera)
        self.run.take_phone(Pose(spot.real + noise(0, .003), spot.imag + noise(0, .003),
                                 azimuth + self.turn), 3, int(now * 1e9))
        if now < self.next_look:
            return
        self.next_look, view, found = now + 0.2, View(1500, 1920, self.TAG), []
        for k, (x, y, side) in enumerate(self.boxes):
            for number in range(4):
                out = cmath.exp(1j * number * math.pi / 2)
                tag = complex(x, y) + out * side / 2
                slant = ((camera - tag) * out.conjugate()).real / max(1e-6, abs(camera - tag))
                others = [(a, b, c / 2, 0) for i, (a, b, c) in enumerate(self.boxes) if i != k]
                if slant > 0.4 and view.sees(camera, azimuth, tag, turning, others):
                    far = abs(tag - camera)
                    wrong = complex(noise(0, .01 * far), noise(0, .01 * far))
                    place = self.to_world(tag + wrong)
                    found.append({'tag': 4 * k + number, 'pixels': 1500 * self.TAG / far,
                                  'distance_m': far, 'world': [place.real, place.imag, 0.0]})
        self.run.take_look({
            'device_time_ns': int(now * 1e9), 'tracking': 3, 'tags': found, 'focal': 1500.0,
            'width': 1920, 'camera': [spot.real, spot.imag, 0.0],
            'azimuth': azimuth + self.turn, 'elevation': 0.0})


def place_boxes(count, floor, seed):
    """Return boxes at random places, none at the start and none close to another."""
    choose, boxes = random.Random(seed), []
    while len(boxes) < count:
        side = choose.choice((0.12, 0.16, 0.20))
        x, y = (choose.uniform(-floor / 2 + 0.2, floor / 2 - 0.2) for _ in 'xy')
        if math.hypot(x, y) > 0.35 and all(math.hypot(x - a, y - b) > 0.45 for a, b, _ in boxes):
            boxes.append((round(x, 2), round(y, 2), side))
    return boxes


def with_boxes(job):
    """Carry out one run among boxes. Return cells, time of the first touch or None, path."""
    count, avoid, goals, floor, heading, latency, seed = job
    clock = explorer.time = Clock()
    dash = TaggedRoom(clock, heading, floor, latency, place_boxes(count, floor, seed), seed)
    with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
        args = explorer.parse(['--floor', str(floor), '--fake', '--goals', goals, '--out', folder,
                               '--start-heading', str(heading)])
        args.tags, args.avoid = dash.tags, avoid
        run = dash.run = explorer.Explorer(args, dash)
        run.start_asked.set()
        run.run()
        files = read(run.recording.folder)
    s = files.summary
    return s['covered_cells'], dash.touched, s['path_m'], s['reason'], s['sight']


def compare_with_boxes(args, cases):
    jobs = {avoid: [(args.boxes, avoid, args.goals, args.floor, *case, seed)
                    for seed, case in enumerate(cases)] for avoid in (False, True)}
    with Pool() as pool:
        found = {avoid: pool.map(with_boxes, jobs[avoid], chunksize=1) for avoid in jobs}
    print(f'{args.runs} simulated runs each, {args.boxes} boxes with tags, floor {args.floor} m, '
          f'rule {args.goals}')
    for avoid, runs in found.items():
        cells = [r[0] for r in runs]
        reasons = sorted({r[3] for r in runs})
        print(f'{"with" if avoid else "without"} --avoid: {sum(r[1] is not None for r in runs)} '
              f'runs touch a box; cells {min(cells)}/{median(cells):.0f}/{max(cells)}; '
              f'looked at {median(r[4]["share_looked_at"] for r in runs):.0%} of the map; '
              f'ended by {", ".join(reasons)}')


def read(folder):
    """Read all files of a recording."""
    out = {p.stem: json.loads(p.read_text()) for p in folder.glob('*.json')}
    for p in folder.glob('*.jsonl'):
        out[p.stem] = [json.loads(line) for line in p.read_text().splitlines()]
    return SimpleNamespace(**out)


def turning(files):
    """Return the seconds in which the robot was told to turn on the spot."""
    d = files.decisions
    return sum(b['t'] - a['t'] for a, b in zip(d, d[1:]) if a['lin'] == 0)


def one(job):
    """Carry out one run and return what matters for the comparison."""
    goals, floor, heading, latency = job
    clock = explorer.time = Clock()
    dash = WalledDash(clock, heading, floor, latency)
    with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
        args = explorer.parse(['--floor', str(floor), '--fake', '--goals', goals, '--out', folder,
                               '--start-heading', str(heading)])
        run = explorer.Explorer(args, dash)
        run.start_asked.set()
        run.run()
        files = read(run.recording.folder)
    s = files.summary
    assert s['reason'] == 'time limit', s['reason']
    return s['covered_cells'], turning(files), s['path_m'], s['gain'], s['revisits']


def main():
    parser = argparse.ArgumentParser(description='Compare the rules for choosing a goal.')
    parser.add_argument('--runs', type=int, default=80, help='of each rule (default: 80)')
    parser.add_argument('--floor', type=float, default=1.8, help='metres (default: 1.8)')
    parser.add_argument('--boxes', type=int, default=0, help='obstacles with tags on the floor')
    parser.add_argument('--goals', choices=('nearest', 'soonest'), default='nearest',
                        help='rule used with --boxes (default: nearest)')
    args = parser.parse_args()
    cases = [(165 + 2 * (n % 16), round(0.1 + 0.1 * (n % 5), 1)) for n in range(args.runs)]
    if args.boxes:
        compare_with_boxes(args, cases)
        return
    names = 'cells covered', 'turning on the spot, s', 'path, m', 'gain', 'revisits'
    with Pool() as pool:
        found = {rule: pool.map(one, [(rule, args.floor, *case) for case in cases], chunksize=1)
                 for rule in ('nearest', 'soonest')}
    print(f'{args.runs} simulated runs of each rule, floor {args.floor} m: '
          'lowest, median, highest')
    print(f'{"":24}{"nearest":^24}{"soonest":^24}')
    for k, name in enumerate(names):
        digits = 0 if k in (0, 1, 4) else 2
        cells = []
        for runs in found.values():
            values = [run[k] for run in runs]
            three = min(values), median(values), max(values)
            cells.append(' '.join(f'{v:6.{digits}f}' for v in three))
        print(f'{name:24}' + '    '.join(f'{c:20}' for c in cells).rstrip())


if __name__ == '__main__':
    main()
