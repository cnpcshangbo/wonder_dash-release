#!/usr/bin/env python3
"""
Work out the results of a recorded exploration run. Needs Python 3.10+, nothing else.

    python3 tools/analyze_exploration.py data/frontier-run2
    python3 tools/analyze_exploration.py data/frontier-run2 --svg map.svg

It answers four questions: did the robot drive towards its goals, where did the time go, how far
apart are phone and odometry, and how much does the path depend on the assumed track width?
The folder's README explains the files.
"""
import argparse
from bisect import bisect_left
import cmath
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys

METRES_PER_TICK = 0.192e-3      # from one camera measurement, give or take 3%
PHONE_LEAD = 0.05               # s by which phone poses run ahead of robot packets
SETTLED = 10.0                  # s; the phone's position shifted by about 5 cm before this


class Series:
    """Values over time, straight lines in between. Positions are complex numbers: x + iy."""

    def __init__(self, times, values):
        self.times, self.values = times, values

    def __call__(self, t):
        k = min(max(bisect_left(self.times, t), 1), len(self.times) - 1)
        t0, t1 = self.times[k - 1], self.times[k]
        part = min(max((t - t0) / (t1 - t0), 0), 1)
        return self.values[k - 1] + part * (self.values[k] - self.values[k - 1])


def read(path):
    """Read a CSV file with one header line; empty cells become None."""
    with open(path, newline='') as f:
        rows = []
        for row in csv.DictReader(f):
            rows.append({k: v if k in ('why', 'phase') else float(v) if v else None
                         for k, v in row.items()})
        return rows


def every(step, start, end):
    """Return times from start to end, end not included."""
    return [start + step * k for k in range(int((end - start) / step))]


def path_length(points):
    return sum(abs(b - a) for a, b in zip(points, points[1:]))


class Run:
    """One recorded run. Time 0 is when exploring began, position 0 where it began."""

    def __init__(self, folder):
        folder = Path(folder)
        self.about = json.loads((folder / 'run.json').read_text())
        self.end = self.about['explored_s']
        self.robot = read(folder / 'robot.csv')
        self.phone_rows = read(folder / 'phone.csv')
        self.goals = read(folder / 'goals.csv')
        self.program = read(folder / 'program.csv')
        self.snapshots = read(folder / 'snapshots.csv')
        if not self.program or not any(0 <= r['t'] <= self.end for r in self.robot):
            raise ValueError('this run is too short: the robot had not begun to explore')

        first = next(r for r in self.robot if r['t'] >= 0)
        start = complex(first['x'], first['y'])
        times = [r['t'] for r in self.robot]
        self.odometry = Series(times, [complex(r['x'], r['y']) - start for r in self.robot])
        self.heading = Series(times, [r['heading'] for r in self.robot])
        self.phone = Series([r['t'] for r in self.phone_rows], [
            complex(r['x'], r['y']) for r in self.phone_rows]) if self.phone_rows else None


def gains(run, position, start=0.0, end=math.inf):
    """
    Return metres closer to the goal per metre driven, for each half second.

    +1 is straight towards the goal, 0 sideways, -1 straight away from it. Windows in which the
    robot moved less than 3 cm or the goal changed do not count.
    """
    result, last = [], None
    for row in run.snapshots:
        if row['goal_x'] is None or row['phase'] != 'GO' or not start <= row['t'] <= end:
            last = None
            continue
        goal, here = complex(row['goal_x'], row['goal_y']), position(row['t'])
        if last and last[0] == goal and abs(here - last[1]) > 0.03:
            before = abs(last[1] - goal)
            result.append((before - abs(here - goal)) / abs(here - last[1]))
        last = goal, here
    return result


def covered_cells(run):
    """Return the cells counted as covered: 5 x 5 around the robot's centre, about its own size."""
    cell, bound = run.about['cell_m'], run.about['bound_m']
    count = round(2 * bound / cell)
    cells = set()
    for row in run.program:
        i, j = int((row['x'] + bound) / cell), int((row['y'] + bound) / cell)
        cells |= {(i + a, j + b) for a in range(-2, 3) for b in range(-2, 3)
                  if 0 <= i + a < count and 0 <= j + b < count}
    return cells


def time_budget(run):
    """Return the seconds in which the program asked for turning on the spot, and for driving."""
    turning = driving = 0.0
    for a, b in zip(run.program, run.program[1:]):
        if a['speed'] == 0:
            turning += b['t'] - a['t']
        else:
            driving += b['t'] - a['t']
    return turning, driving


def align(run, start, end):
    """
    Find the angle and offset between phone and odometry from one part of a run.

    Returns (turn, offset) with phone = offset + turn * odometry. `turn` has length 1, so the
    scale is left alone.
    """
    times = every(0.05, start, end)
    ours = [run.odometry(t + PHONE_LEAD) for t in times]
    theirs = [run.phone(t) for t in times]
    our_mean, their_mean = sum(ours) / len(ours), sum(theirs) / len(theirs)
    turn = sum((p - our_mean).conjugate() * (q - their_mean) for p, q in zip(ours, theirs))
    turn /= abs(turn)
    return turn, their_mean - turn * our_mean


def gaps(run, alignment, start, end):
    """Return the distances between odometry and the aligned phone, 20 times a second."""
    turn, offset = alignment
    return [abs((run.phone(t) - offset) / turn - run.odometry(t + PHONE_LEAD))
            for t in every(0.05, start, end)]


def wheel_path(run, track=None):
    """
    Work out the path from the encoder ticks alone: dead reckoning.

    With a track width in metres, the heading comes from the wheels too. Without one, it is the
    robot's own heading.
    """
    rows = [r for r in run.robot if 0 <= r['t'] <= run.end]
    place, heading = 0j, rows[0]['heading']
    points = [place]
    for a, b in zip(rows, rows[1:]):
        left = (b['left_ticks'] - a['left_ticks']) * METRES_PER_TICK
        right = (b['right_ticks'] - a['right_ticks']) * METRES_PER_TICK
        turned = (right - left) / track if track else b['heading'] - a['heading']
        place += (left + right) / 2 * cmath.exp(1j * (heading + turned / 2))
        heading += turned
        points.append(place)
    return points


def results(run):
    """Return all results as a dictionary, in metres, seconds and degrees."""
    half = run.end / 2
    turning, driving = time_budget(run)
    towards_goal = gains(run, run.odometry)
    found = {
        'explored_s': run.end,
        'goals': len(run.goals),
        'gain': median(towards_goal) if towards_goal else None,
        'gain_lowest': min(towards_goal, default=None),
        'gain_windows': len(towards_goal),
        'covered_cells': len(covered_cells(run)),
        'path_m': path_length([run.odometry(t) for t in every(0.5, 0, run.end + 0.5)]),
        'farthest_m': max(max(abs(r['x']), abs(r['y'])) for r in run.program),
        'turning_s': turning,
        'driving_s': driving,
        'infrared_most': max(max(r['ir_1'], r['ir_2']) for r in run.robot
                             if 0 <= r['t'] <= run.end),
        'phone': [],
        'wheels': [],
    }
    parts = (SETTLED, half), (half, run.end)
    for fitted, tested in (parts, parts[::-1]) if run.phone and half > SETTLED else ():
        alignment = align(run, *fitted)
        apart = gaps(run, alignment, *tested)
        turn, offset = alignment
        by_phone = gains(run, lambda t: (run.phone(t - PHONE_LEAD) - offset) / turn, *tested)
        found['phone'].append({
            'fitted_s': fitted, 'tested_s': tested,
            'angle_deg': math.degrees(cmath.phase(turn)) % 360,
            'gap_median_m': median(apart), 'gap_most_m': max(apart),
            'gain': median(by_phone) if by_phone else None, 'gain_windows': len(by_phone)})
    own = [run.odometry(r['t']) for r in run.robot if 0 <= r['t'] <= run.end]
    for track in (None, 0.090, 0.094, 0.098):
        points = wheel_path(run, track)
        found['wheels'].append({
            'track_m': track, 'end_gap_m': abs(points[-1] - own[-1]),
            'gap_most_m': max(abs(p - q) for p, q in zip(points, own))})
    return found


def report(found):
    """Print the results for people."""
    print(f'Explored {found["explored_s"]:.0f} s, {found["goals"]} goals, '
          f'path {found["path_m"]:.2f} m, at most {found["farthest_m"]:.2f} m from the start')
    print(f'Covered {found["covered_cells"]} cells of 5 cm, '
          f'{found["covered_cells"] * 0.0025:.2f} m2')
    if found['gain_windows']:
        print(f'Gain towards the goal {found["gain"]:+.3f}, median of {found["gain_windows"]} '
              f'windows, lowest {found["gain_lowest"]:+.2f}')
    print(f'Told to turn on the spot for {found["turning_s"]:.0f} s, '
          f'to drive for {found["driving_s"]:.0f} s')
    print(f'Front infrared at most {found["infrared_most"]:.0f}')
    if found['phone']:
        print('\nPhone against odometry. Angle from one part of the run, distance in the other:')
    for r in found['phone']:
        print('  {:.0f} to {:.0f} s gives'.format(*r['fitted_s']), f'{r["angle_deg"]:.1f} deg;',
              'from {:.0f} to {:.0f} s they are'.format(*r['tested_s']),
              f'{100 * r["gap_median_m"]:.1f} cm apart (median), '
              f'{100 * r["gap_most_m"]:.1f} at most;',
              f'gain by the phone {r["gain"]:+.3f}' if r['gain_windows'] else '')
    print('\nEncoder ticks only, against the position the robot reports:')
    for r in found['wheels']:
        name = f'track {1000 * r["track_m"]:.0f} mm' if r['track_m'] else "robot's own heading"
        print(f'  {name:20} {100 * r["end_gap_m"]:5.1f} cm apart at the end, '
              f'{100 * r["gap_most_m"]:.1f} at most')


def draw(run, file):
    """Write a map as SVG: covered cells, goals, and the paths by odometry and phone."""
    size, view = 640, run.about['bound_m'] + 0.15
    scale = size / 2 / view
    cell, bound = run.about['cell_m'], run.about['bound_m']
    with_phone = run.phone and run.end > 2 * SETTLED

    def at(p):
        return size / 2 + p.real * scale, size / 2 - p.imag * scale

    def line(points, colour):
        text = ' '.join('{:.1f},{:.1f}'.format(*at(p)) for p in points)
        return (f'<polyline points="{text}" fill="none" stroke="{colour}" stroke-width="3" '
                'stroke-linejoin="round"/>')

    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {size} {size + 96}" '
             'font-family="Helvetica, Arial, sans-serif" font-size="16">',
             '<rect width="100%" height="100%" fill="#ffffff"/>']
    for i, j in sorted(covered_cells(run)):
        x, y = at(complex(-bound + i * cell, -bound + (j + 1) * cell))
        parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{cell * scale:.1f}" '
                     f'height="{cell * scale:.1f}" fill="#dcefe2" stroke="#ffffff"/>')
    x, y = at(complex(-bound, bound))
    parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{2 * bound * scale:.1f}" '
                 f'height="{2 * bound * scale:.1f}" fill="none" stroke="#8a8a8a" '
                 'stroke-dasharray="6 5"/>')
    times = every(0.1, 0, run.end)
    if with_phone:
        turn, offset = align(run, SETTLED, run.end)
        parts.append(line([(run.phone(t - PHONE_LEAD) - offset) / turn for t in times], '#d9601a'))
    parts.append(line([run.odometry(t) for t in times], '#1f6fb4'))
    for goal in run.goals:
        x, y = at(complex(goal['goal_x'], goal['goal_y']))
        parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="#ffffff" stroke="#333333" '
                     'stroke-width="2"/>')
    for name, place in (('start', 0j), ('end', run.odometry(run.end))):
        x, y = at(place)
        parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="7" fill="#111111"/>'
                     f'<text x="{x - 13:.1f}" y="{y + 6:.1f}" font-weight="bold" '
                     f'text-anchor="end">{name}</text>')
    x, y = at(complex(-bound, -bound - 0.05))
    parts.append(f'<path d="M{x:.1f} {y:.1f}h{0.5 * scale:.1f}" stroke="#111111" '
                 f'stroke-width="3"/><text x="{x + 0.5 * scale + 10:.1f}" y="{y + 5:.1f}">'
                 '0.5 m</text>')
    row, note = size + 16, ''
    if run.about.get('robot') == 'simulated':
        note = ' Simulated robot.'
    if with_phone:
        note += ' The phone is recorded only: it does not steer and is not fused.'
        parts.append(f'<path d="M160 {row}h30" stroke="#d9601a" stroke-width="4"/>'
                     f'<text x="198" y="{row + 5}">phone, axes turned to fit</text>')
    parts.append(f'<path d="M20 {row}h30" stroke="#1f6fb4" stroke-width="4"/>'
                 f'<text x="58" y="{row + 5}">odometry</text>'
                 f'<circle cx="412" cy="{row}" r="5" fill="#ffffff" stroke="#333333" '
                 f'stroke-width="2"/><text x="426" y="{row + 5}">goal</text>'
                 f'<rect x="486" y="{row - 8}" width="16" height="16" fill="#dcefe2"/>'
                 f'<text x="510" y="{row + 5}">covered</text>'
                 f'<text x="20" y="{row + 38}" fill="#444444">{run.about["date"]}, '
                 f'{run.end:.0f} s.{note}</text>'
                 f'<text x="20" y="{row + 62}" fill="#444444">Dashed: the area the robot may '
                 f'choose goals in, {2 * bound:.1f} m wide.</text></svg>')
    Path(file).write_text('\n'.join(parts) + '\n')


def main():
    parser = argparse.ArgumentParser(description='Work out the results of an exploration run.')
    parser.add_argument('folder', help='for example data/frontier-run2')
    parser.add_argument('--svg', help='also draw a map into this file')
    parser.add_argument('--json', action='store_true', help='print the results as JSON')
    args = parser.parse_args()
    try:
        run = Run(args.folder)
    except (OSError, ValueError) as error:
        sys.exit(f'cannot analyse {args.folder}: {error}')
    found = results(run)
    if args.json:
        print(json.dumps(found, indent=1))
    else:
        report(found)
    if args.svg:
        draw(run, args.svg)


if __name__ == '__main__':
    main()
