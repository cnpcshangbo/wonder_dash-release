#!/usr/bin/env python3
"""
Turn a recording of explorer.py into the small CSV files that tools/analyze_exploration.py reads.

    python3 exploration/export.py runs/20270105-100000-explore data/my-run

data/frontier-run2/README.md explains the files. They hold no address, no time of day and nothing
from the robot's microphone, so they are also the better form for sharing. The date stays in.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
if (HERE.parent / 'wonder_dash_driver').is_dir():
    sys.path.insert(0, str(HERE.parent / 'wonder_dash_driver'))

from wonder_dash_driver import protocol  # noqa: E402

BEFORE, AFTER = 5.0, 0.7      # s to keep from before the start and after the end
SETTINGS = ('robot', 'goal_rule', 'prediction', 'cell_m', 'bound_m', 'limit_m', 'floor_m',
            'speed_asked_mps', 'turn_asked_radps', 'max_seconds', 'ir_obstacle',
            'start_heading_deg')


def unwrap(values, period):
    """Remove the jumps of a counter that starts again after every ``period``."""
    out = [values[0]]
    for a, b in zip(values, values[1:]):
        out.append(out[-1] + math.remainder(b - a, period))
    return out


def export(recording, folder):
    recording, folder = Path(recording), Path(folder)

    def rows(name):
        with open(recording / f'{name}.jsonl', encoding='utf-8') as file:
            return [json.loads(line) for line in file]

    def write(name, head, lines):
        with open(folder / name, 'w', newline='', encoding='utf-8') as file:
            writer = csv.writer(file, lineterminator='\n')
            writer.writerow(head)
            writer.writerows(lines)

    meta = json.loads((recording / 'meta.json').read_text(encoding='utf-8'))
    if 'started_t' not in meta:
        raise ValueError('this run ended before the robot began to explore')
    events, start = rows('events'), meta['started_t']
    end = next(e for e in events if e['type'] == 'end')
    folder.mkdir(parents=True)

    def when(t):
        return f'{t - start:.4f}'

    def wanted(t):
        return start - BEFORE <= t <= end['t'] + AFTER

    packets = [(r['t'], protocol.decode_dash(bytes.fromhex(r['data'])))
               for r in rows('packets') if r['kind'] == 'dash']
    times = [t for t, _ in packets]
    columns = [unwrap([getattr(s, name) for _, s in packets], period) for name, period in (
        ('pose_x', 4.096), ('pose_y', 4.096), ('pose_theta', 65.536), ('left_ticks', 65536),
        ('right_ticks', 65536))]
    kept = [k for k, t in enumerate(times) if wanted(t)]
    x, y, heading, left, right = columns
    write('robot.csv', ['t', 'x', 'y', 'heading', 'left_ticks', 'right_ticks', 'ir_1', 'ir_2',
                        'ir_rear'],
          [[when(times[k]), f'{x[k]:.3f}', f'{y[k]:.3f}', f'{heading[k]:.3f}',
            round(left[k] - left[kept[0]]), round(right[k] - right[kept[0]]),
            *packets[k][1].reflectance] for k in kept])

    phone = rows('phone_pose')
    # From the phone's clock to the computer's: the shortest delay seen is taken as none.
    shift = min((r['t'] - r['device_time_ns'] / 1e9 for r in phone), default=0.0)
    lines = []
    for r in phone:
        t, pose = r['device_time_ns'] / 1e9 + shift, r['world_tf_device']
        if wanted(t):
            lines.append([when(t), *(f'{pose[k][3]:.5f}' for k in range(3)),
                          *(f'{-pose[k][2]:.5f}' for k in range(3)), r['tracking']])
    write('phone.csv', ['t', 'x', 'y', 'z', 'camera_x', 'camera_y', 'camera_z', 'tracking'], lines)

    def point(goal):
        return [round(v, 3) for v in goal] if goal else ['', '']

    write('goals.csv', ['t', 'goal_x', 'goal_y', 'why'],
          [[when(e['t']), *point(e['goal']), e['why']]
           for e in events if e['type'] == 'goal' and e['goal']])
    write('program.csv', ['t', 'x', 'y', 'heading', 'speed', 'turn'],
          [[when(d['t']), d['x'], d['y'], d['heading'], d['lin'], d['ang']]
           for d in rows('decisions')])
    write('snapshots.csv', ['t', 'goal_x', 'goal_y', 'phase', 'covered_cells'],
          [[when(s['t']), *point(s['goal']), s['phase'], s['covered']] for s in rows('snapshots')])
    about = {name: meta.get(name) for name in SETTINGS}
    about.update(date=meta['started'][:10], ended_by=end['reason'],
                 explored_s=round(end['t'] - start, 2))
    (folder / 'run.json').write_text(json.dumps(about, indent=1) + '\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description='Turn a recording into small CSV files.')
    parser.add_argument('recording', help='folder made by explorer.py, in runs/')
    parser.add_argument('folder', help='new folder for the CSV files')
    args = parser.parse_args()
    try:
        export(args.recording, args.folder)
    except (OSError, ValueError) as error:
        sys.exit(f'cannot export: {error}')
    print(f'python3 tools/analyze_exploration.py {args.folder}')


if __name__ == '__main__':
    main()
