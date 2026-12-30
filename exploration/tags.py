#!/usr/bin/env python3
"""
Find printed AprilTags in the phone's pictures, live or in a recording, and print tags.

    python3 exploration/tags.py print 1-8 --size 0.10 tags.html    # open, print at 100 %
    python3 exploration/tags.py find phone.mcap --tags tags.json   # what did the camera see?
    python3 exploration/tags.py find phone.mcap --tags tags.json --run runs/<run>

With --run it also works out where the tags stand on the robot's map and which part of the floor
the camera looked at, and writes tags_found.jsonl and seen.json into that folder. tags.jsonl, which
explorer.py --tags has written during the run, stays as it is, to compare the two.

Needs: pip install opencv-python-headless 'imuninn[video,mcap]'. `print` works without imuninn.

An obstacle without a tag is not found. Put a tag on every side from which the robot can come.
"""
import argparse
import json
import math
from pathlib import Path
import queue
import signal
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

FAMILY = cv2.aruco.DICT_APRILTAG_36h11
SQUARES = 8               # across a printed tag, with its black edge
RATE = 6.0                # pictures searched per second


def load_tags(path):
    """
    Read tags.json: for each number its side and the radius of what it stands on, in metres.

        {"1": {"size_m": 0.10, "radius_m": 0.12}, ...}

    size_m is the side of the black square, measured on paper. radius_m is how far the obstacle
    reaches from the tag.
    """
    tags = json.loads(Path(path).read_text(encoding='utf-8'))
    for number, tag in tags.items():
        if not number.isdigit() or not 0 <= int(number) < 587:
            raise ValueError(f'tag {number!r}: the number must be 0 to 586')
        for name, least, most in (('size_m', 0.02, 0.5), ('radius_m', 0.01, 0.5)):
            if not least <= tag.get(name, 0) <= most:
                raise ValueError(f'tag {number}: {name} must be {least} to {most}')
    if not tags:
        raise ValueError('no tags in this file')
    return tags


class Finder:
    """Finds tags of the family 36h11 and works out where they are, seen from the camera."""

    def __init__(self, tags):
        self.size = {int(number): tag['size_m'] for number, tag in tags.items()}
        settings = cv2.aruco.DetectorParameters()
        settings.errorCorrectionRate = 0.0       # a damaged code does not count
        settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(FAMILY), settings)

    def look(self, picture, focal, middle):
        """
        Return [(number, width in pixels, (right, down, ahead) in metres)] for one grey picture.

        ``focal`` is (fx, fy) and ``middle`` (cx, cy), in pixels. The tilt of a small tag is
        ambiguous in one picture, so only its place is returned.
        """
        corners, numbers, _ = self.detector.detectMarkers(picture)
        camera = np.array([[focal[0], 0, middle[0]], [0, focal[1], middle[1]], [0, 0, 1.0]])
        found = []
        for square, number in zip(corners, numbers.ravel() if numbers is not None else ()):
            if int(number) not in self.size:
                continue
            half = self.size[int(number)] / 2
            model = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0],
                              [-half, -half, 0]], dtype=np.float64)
            good, _, place = cv2.solvePnP(model, square.reshape(4, 2).astype(np.float64), camera,
                                          None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if good:
                sides = square.reshape(4, 2) - np.roll(square.reshape(4, 2), 1, axis=0)
                width = float(np.hypot(*sides.T).max())
                found.append((int(number), round(width, 1),
                              tuple(float(v) for v in place.ravel())))
        return found


class Decoder:
    """
    Turns H.264 frames into grey pictures, each with the time and lens of its own frame.

    iMuninn's own decoder works on several frames at once and hands a picture out many frames
    later, 16 on a computer with 16 threads. While turning, half a second is 10 degrees or more.
    """

    def __init__(self):
        import av
        self.av, self.codec = av, av.CodecContext.create('h264', 'r')
        self.codec.thread_type = 'SLICE'         # no waiting for the frames after it
        self.begun, self.lens = False, {}

    def take(self, sample):
        """Take one frame. Return [(time in ns, picture, lens)], usually one."""
        if not (self.begun or sample.keyframe):
            return []
        self.begun, now = True, sample.header.device_time_ns
        packet = self.av.Packet(bytes(sample.data))
        packet.pts = now
        self.lens = {t: lens for t, lens in self.lens.items() if now - t < 2e9}
        self.lens[now] = sample.intrinsics
        try:
            pictures = self.codec.decode(packet)
        except self.av.error.InvalidDataError:   # a damaged frame; the next key frame repairs it
            return []
        return [(p.pts, p.to_ndarray(format='gray'), self.lens[p.pts]) for p in pictures
                if p.pts in self.lens]


class Pairs:
    """
    Turns the phone's stream of pictures and poses into sightings.

    A picture and the pose of the same moment carry the same time from the phone's clock, so no
    clock of the robot or the computer takes part.
    """

    APART = 5_000_000     # ns between a picture and its pose, at most

    def __init__(self, tags, rate=RATE):
        self.finder, self.decoder = Finder(tags), Decoder()
        self.gap_ns, self.next_ns = int(1e9 / rate), 0
        self.poses, self.waiting, self.dropped = [], [], 0

    def take(self, stream, sample):
        """Take one message. Return a list of dicts, one per picture that was searched."""
        if stream == 'ar_pose':
            self.poses = self.poses[-120:] + [sample]
        elif stream == 'rgb':
            for now, picture, lens in self.decoder.take(sample):
                if now >= self.next_ns:
                    self.next_ns = now + self.gap_ns
                    self.waiting.append((now, picture, lens))
        return self._match()

    def _match(self):
        done = []
        while self.waiting and self.poses:
            now, picture, lens = self.waiting[0]
            pose = min(self.poses, key=lambda p: abs(p.device_time_ns - now))
            if abs(pose.device_time_ns - now) > self.APART:
                if self.poses[-1].device_time_ns < now and len(self.waiting) < 10:
                    break                        # its pose may still be on the way
                self.waiting.pop(0)
                self.dropped += 1
                continue
            self.waiting.pop(0)
            done.append(self._search(now, picture, lens, pose))
        return done

    def _search(self, now, picture, lens, pose):
        world, tags = pose.world_tf_camera, []
        found = self.finder.look(picture, (lens.fx, lens.fy), (lens.cx, lens.cy))
        for number, width, place in found:
            point = world @ np.array([*place, 1.0])
            tags.append({'tag': number, 'pixels': width,
                         'distance_m': round(float(np.linalg.norm(place)), 3),
                         'world': [round(float(v), 4) for v in point[:3]]})
        ahead = world[:3, 2]
        return {'device_time_ns': int(now), 'tracking': int(pose.tracking), 'tags': tags,
                'camera': [round(float(v), 4) for v in world[:3, 3]],
                'azimuth': round(math.atan2(ahead[1], ahead[0]), 5),
                'elevation': round(math.asin(max(-1.0, min(1.0, float(ahead[2])))), 5),
                'focal': round(lens.fx, 1), 'width': lens.width}


def watch(address, tags, out):
    """
    Search the live pictures and put what is found into the queue ``out``.

    Runs as a process of its own, so that searching pictures cannot slow down the program that
    drives. If the queue is full, sightings are lost, never the time of the reader.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl-C is for the program that drives

    def put(item):
        try:
            out.put_nowait(item)
        except queue.Full:
            pass

    try:
        import imuninn
        device = imuninn.connect(address, timeout=10)
        device.subscribe(['ar_pose', 'rgb'])
        device.start()
        pairs = Pairs(tags)
        for stream, sample in device.iter(timeout=3600):
            for look in pairs.take(stream, sample):
                put(look)
        put({'error': 'the phone stopped sending'})
    except Exception as error:
        put({'error': f'{type(error).__name__}: {error}'})


def read_recording(path, tags, model=None, rate=RATE):
    """Yield the looks of a recording made with `imuninn record`."""
    from imuninn import mcap_io
    pairs = Pairs(tags, rate)
    for stream, sample in mcap_io.replay(path, model=model):
        yield from pairs.take(stream, sample)


# --- together with a recorded run --------------------------------------------

def add_to_run(looks, tags, folder):
    """
    Place the tags on the robot's map of a recorded run, as explorer.py would have done live.

    Writes tags_found.jsonl and seen.json, and returns the finished layer and what happened.
    """
    import explorer
    from phone_map import Sight
    folder = Path(folder)

    def rows(name):
        with open(folder / f'{name}.jsonl', encoding='utf-8') as file:
            return [json.loads(line) for line in file]

    meta = json.loads((folder / 'meta.json').read_text(encoding='utf-8'))
    phone = rows('phone_pose')
    if not phone:
        raise ValueError('this run has no phone poses')
    # From the phone's clock to the computer's: the shortest delay seen is taken as none.
    shift = min(r['t'] - r['device_time_ns'] / 1e9 for r in phone)
    grid, events = explorer.Grid(meta['floor_m']), []
    sight = Sight(tags, grid.bound, explorer.CELL)
    moments = [(d['t'], 0, d) for d in rows('decisions')]
    moments += [(r['device_time_ns'] / 1e9 + shift, 1, r) for r in phone]
    moments += [(k['device_time_ns'] / 1e9 + shift, 2, k) for k in looks]
    begun = False
    with open(folder / 'tags_found.jsonl', 'w', encoding='utf-8') as file:
        for t, kind, row in sorted(moments, key=lambda m: m[:2]):
            if kind == 0:
                begun = True
                heading = row['heading'] if 'heading' in row else row['th']
                sight.robot(row['x'], row['y'], heading)
            elif begun and kind == 1:
                pose = row['world_tf_device']
                events += [dict(event, t=round(t, 3)) for event in sight.phone(
                    row['device_time_ns'] / 1e9, (pose[0][3], pose[1][3]),
                    math.atan2(-pose[1][2], -pose[0][2]), row['tracking'])]
            elif begun:
                events += [dict(event, t=round(t, 3)) for event in sight.look(row)]
                file.write(json.dumps(dict(row, t=round(t, 4))) + '\n')
    (folder / 'seen.json').write_text(json.dumps(sight.report(), indent=1), encoding='utf-8')
    return sight, events


# --- printing ----------------------------------------------------------------

def page(numbers, size):
    """Return a web page with one tag per sheet and a ruler to check the printed size."""
    dictionary = cv2.aruco.getPredefinedDictionary(FAMILY)
    side, sheets = size * 1000, []
    step = side / SQUARES
    for number in numbers:
        squares = cv2.aruco.generateImageMarker(dictionary, number, SQUARES)
        dark = ''.join(
            f'<rect x="{step * (i + 1):.3f}" y="{step * (j + 1):.3f}" width="{step + .02:.3f}" '
            f'height="{step + .02:.3f}"/>'
            for j in range(SQUARES) for i in range(SQUARES) if squares[j, i] < 128)
        full = side + 2 * step
        sheets.append(
            f'<section><svg width="{full}mm" height="{full}mm" viewBox="0 0 {full} {full}">{dark}'
            f'</svg><p>Tag {number}, family 36h11. The black square must measure {side:.0f} mm. '
            'Keep the white edge. This line must measure 100 mm:</p>'
            '<svg width="100mm" height="3mm"><rect width="100mm" height="1mm"/></svg></section>')
    return ('<!doctype html><meta charset="utf-8"><title>AprilTags</title><style>'
            'section{page-break-after:always;text-align:center;font-family:sans-serif}'
            'svg{shape-rendering:crispEdges}</style>' + '\n'.join(sheets) + '\n')


def number_list(text):
    """Read '1-4,7' as [1, 2, 3, 4, 7]."""
    numbers = []
    for part in text.split(','):
        first, _, last = part.partition('-')
        numbers += range(int(first), int(last or first) + 1)
    if not numbers or not all(0 <= n < 587 for n in numbers):
        raise argparse.ArgumentTypeError('numbers must be 0 to 586, such as 1-8')
    return numbers


def summary(looks):
    """Return one line per tag: how often, how wide, how far."""
    lines = []
    for number in sorted({tag['tag'] for look in looks for tag in look['tags']}):
        seen = [tag for look in looks for tag in look['tags'] if tag['tag'] == number]
        width, far = [s['pixels'] for s in seen], [s['distance_m'] for s in seen]
        lines.append(f'tag {number}: in {len(seen)} pictures, {min(width):.0f} to '
                     f'{max(width):.0f} pixels wide, {min(far):.2f} to {max(far):.2f} m away')
    return lines


def main():
    parser = argparse.ArgumentParser(description='Print AprilTags, or find them in a recording.')
    commands = parser.add_subparsers(dest='command', required=True)
    printing = commands.add_parser('print', help='make a page to print')
    printing.add_argument('numbers', type=number_list, help='such as 1-8 or 1,2,5')
    printing.add_argument('file', help='web page to write')
    printing.add_argument('--size', type=float, default=0.10,
                          help='side of the black square in metres (default: 0.10)')
    finding = commands.add_parser('find', help='find tags in a recording of the phone')
    finding.add_argument('recording', help='.mcap file made with: imuninn record -o phone.mcap')
    finding.add_argument('--tags', required=True, help='tags.json, see load_tags in this file')
    finding.add_argument('--run', help='recording of explorer.py from the same time')
    finding.add_argument('--picture', help='also save one picture, to see what the camera sees')
    args = parser.parse_args()
    if args.command == 'print':
        if not 0.02 <= args.size <= 0.17:
            parser.error('--size must be 0.02 to 0.17')
        Path(args.file).write_text(page(args.numbers, args.size), encoding='utf-8')
        print(f'{args.file}: {len(args.numbers)} sheets. Print at 100 %, then measure.')
        return
    try:
        tags = load_tags(args.tags)
        if args.picture:
            save_picture(args.recording, args.picture)
        looks = list(read_recording(args.recording, tags))
        if not looks:
            raise ValueError('no picture with a pose in this recording')
        print(f'{len(looks)} pictures searched')
        print('\n'.join(summary(looks)) or 'no tag found')
        if args.run:
            sight, events = add_to_run(looks, tags, args.run)
            for event in events:
                print(f'{event["t"]:.1f} s: {event["type"]} {event.get("tag", "")}'.rstrip())
            for x, y, _, number in sight.discs():
                print(f'tag {number} stands at x {x:+.2f}, y {y:+.2f} m on the map')
            print(f'the camera looked at {sight.share():.0%} of the map')
    except (OSError, ValueError) as error:
        sys.exit(f'cannot search {args.recording}: {error}')


def save_picture(recording, name):
    """Save the middle picture of a recording, to see if the head of the robot is in the way."""
    from imuninn import mcap_io
    frames = [s for stream, s in mcap_io.replay(recording) if stream == 'rgb']
    decoder, last = Decoder(), None
    for frame in frames[:len(frames) // 2 + 1]:
        for _, picture, _ in decoder.take(frame):
            last = picture
    if last is None:
        raise ValueError('no picture in this recording')
    cv2.imwrite(str(name), last)


if __name__ == '__main__':
    main()
