#!/usr/bin/env python3
"""
Let a Dash robot explore a small floor by itself, and record everything it does.

    python3 exploration/explorer.py --floor 1.8 --fake     # simulated robot: try this first
    python3 exploration/explorer.py --floor 1.8            # real robot: read the README first

Then open http://127.0.0.1:8770 and press the buttons:

Prepare   connects, sends only stops for 3 s, then turns the robot to the start heading.
Start     explores until a stop condition is met. One run per launch.
Stop      ends the run. Ctrl-C does too.

--floor is the shorter side of the clear floor in metres, measured with a tape. The map and the
limit at which the robot stops follow from it. Start the robot in the middle.

That limit cannot stop the robot while Bluetooth is down, and it may keep driving then. Close off
the floor on all sides and keep an adult within reach.
"""
import argparse
import cmath
from collections import deque
import datetime
import hashlib
import heapq
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import shutil
import signal
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
# Prefer the driver of this repository to an installed one. It needs no ROS.
if (HERE.parent / 'wonder_dash_driver').is_dir():
    sys.path.insert(0, str(HERE.parent / 'wonder_dash_driver'))
sys.path.insert(0, str(HERE))

from phone_map import distance_to_line, Sight  # noqa: E402, I100
from wonder_dash_driver import protocol  # noqa: E402
from wonder_dash_driver.ble import BleLink  # noqa: E402
from wonder_dash_driver.fake import FakeDash  # noqa: E402
from wonder_dash_driver.link import EventKind  # noqa: E402

# Steering, as in the run of 2026-12-26.
CELL = 0.05               # m, side of a map cell
REACHED = 0.08            # m from a goal at which it counts as reached
SPEED = 0.12              # m/s asked for; about 0.10 driven
TURN = 0.7                # rad/s asked for; about 0.4 turned, because of SCALES
# That run used an older driver with these scales. Its scale for turning was wrong, so the robot
# turned slower than asked. Kept, so that the robot gets the same commands. With the driver's own
# scales it would turn about twice as fast, and nobody has tried that.
SCALES = {'linear_lsb': 0.002, 'angular_lsb': 0.015}
IR_OBSTACLE = 60          # raw infrared above this marks an obstacle; a guess, see docs
IR_AVOID = 100            # above this the robot backs away
# Measured in that run. Used only by the rule 'soonest'.
DRIVE_SPEED = 0.104       # m/s
TURN_SPEED = 0.39         # rad/s
# Used only with --avoid.
CLEARANCE = 0.18          # m from the robot's middle to an obstacle: 0.09 robot, 0.09 error
TRIED = 8                 # goals behind obstacles that are looked at closely, to save time
CAMERA_SILENCE = 1.0      # s without a searched picture or a phone position; then the run ends
CAMERA_WAIT = 20.0        # s to wait for the first picture before the robot moves

# The map follows from the floor.
WALL_MARGIN = 0.25        # m from the limit to the wall: half the robot, stopping, some error
LIMIT_MARGIN = 0.10       # m from the map to the limit, so that only a fault reaches the limit

# These end a run. None of them steers.
MAX_SILENCE = 0.5         # s without a robot packet; at most 0.32 in the recorded run
MAX_STEP = 0.10           # m between two packets; at most 0.017 in our recordings
MAX_TWIST = math.radians(15)      # heading against wheels within 1 s; at most 7 deg recorded
STUCK = (1.5, 50)         # s of driving with fewer wheel ticks than this; normal is over 250
TURN_PER_TICK = 0.192e-3 / 0.094  # rad of turn per tick of difference between the wheels

SETTLE = 3.0              # s of stops only: new connections have dropped after 2.0 to 2.6 s
START_TOLERANCE = math.radians(15)

ADDRESS = re.compile(r'(?:[0-9A-Fa-f]{2}[:_-]){5}[0-9A-Fa-f]{2}|\b\d{1,3}(?:\.\d{1,3}){3}\b')


class RunEnded(Exception):
    """The run is over; the text says why."""


def wrap(angle):
    """Return the same direction between -pi and pi."""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def middle(values):
    """Return the median, or None without values."""
    v = sorted(values)
    return (v[len(v) // 2] + v[(len(v) - 1) // 2]) / 2 if v else None


# --- map and goals -----------------------------------------------------------

class Grid:
    """What the robot knows about the floor: 0 unknown, 1 free, 2 obstacle."""

    def __init__(self, floor):
        if not 1.8 <= floor <= 4.0:
            raise ValueError('the floor must measure 1.8 to 4 m')
        self.floor = floor
        self.limit = round(floor / 2 - WALL_MARGIN, 3)
        half = int((self.limit - LIMIT_MARGIN) / CELL + 1e-6)
        self.bound, self.size = round(half * CELL, 3), 2 * half
        self.cells = [[0] * self.size for _ in range(self.size)]
        self.discs = []                  # obstacles with a tag: (x, y, radius, number)

    def cell_of(self, x, y):
        return int((x + self.bound) / CELL), int((y + self.bound) / CELL)

    def mark(self, x, y, value, reach):
        """Set the cells around a point. An obstacle stays an obstacle."""
        column, row = self.cell_of(x, y)
        for i in range(column - reach, column + reach + 1):
            for j in range(row - reach, row + reach + 1):
                if 0 <= i < self.size and 0 <= j < self.size and self.cells[j][i] != 2:
                    self.cells[j][i] = value

    def frontier(self):
        """Yield the middle of every free cell that touches an unknown one."""
        for j in range(self.size):
            for i in range(self.size):
                if self.cells[j][i] == 1 and any(
                        0 <= i + a < self.size and 0 <= j + b < self.size
                        and self.cells[j + b][i + a] == 0
                        for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1))):
                    yield -self.bound + (i + .5) * CELL, -self.bound + (j + .5) * CELL

    def choose_goal(self, x, y, heading, rule):
        """
        Return the best frontier cell more than 15 cm away, or None.

        'nearest' takes the smallest distance. 'soonest' takes the shortest time, turning
        included: this robot turns so slowly that a near goal behind it can take longer than a
        farther one ahead.
        """
        best, least = None, math.inf
        for goal in self.frontier():
            distance = math.hypot(goal[0] - x, goal[1] - y)
            cost = distance
            if rule == 'soonest':
                turn = abs(wrap(math.atan2(goal[1] - y, goal[0] - x) - heading))
                cost = distance / DRIVE_SPEED + turn / TURN_SPEED
            if distance > 0.15 and cost < least:
                best, least = goal, cost
        return best

    # With --avoid: ways around the obstacles that carry a tag.

    def clear(self, a, b):
        """Return whether the robot can drive straight from a to b and keep its distance."""
        a, b = complex(*a), complex(*b)
        for x, y, radius, _ in self.discs:
            keep = min(radius + CLEARANCE, abs(complex(x, y) - a))     # if nearer, it may leave
            if distance_to_line(complex(x, y), a, b) < keep - 0.005:
                return False
        return True

    def ways(self, start):
        """Return for each cell that can be reached: length of the way, and the cell before."""
        discs = [((x, y), radius + CLEARANCE) for x, y, radius, _ in self.discs]
        found, close, queue = {}, {}, [(0.0, self.cell_of(*start), None)]
        while queue:
            length, cell, before = heapq.heappop(queue)
            if cell in found:
                continue
            found[cell] = length, before
            here = start if before is None else self.middle(cell)
            for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                after = cell[0] + a, cell[1] + b
                if after in found or not (0 <= after[0] < self.size and 0 <= after[1] < self.size):
                    continue
                there = self.middle(after)
                if after not in close:           # obstacles too close to this cell
                    close[after] = [disc for disc, keep in discs if math.dist(disc, there) < keep]
                if all(math.dist(disc, there) >= math.dist(disc, here) for disc in close[after]):
                    heapq.heappush(queue, (length + math.dist(here, there), after, cell))
        return found

    def middle(self, cell):
        return -self.bound + (cell[0] + .5) * CELL, -self.bound + (cell[1] + .5) * CELL

    def choose_way(self, x, y, heading, rule):
        """
        Return the points to drive through, the goal last, or [] if no goal can be reached.

        The rules are those of choose_goal, with the length of the way around obstacles. If no
        goal more than 15 cm away can be reached, a nearer one will do: at the start there is only
        one of those, and an obstacle may stand in front of it.
        """
        found, hidden = [], []                   # (length, points) of ways
        for goal in self.frontier():
            distance = math.hypot(goal[0] - x, goal[1] - y)
            if distance > REACHED:
                (found if self.clear((x, y), goal) else hidden).append((distance, [goal]))
        if hidden:
            ways = self.ways((x, y))
            cells = {self.cell_of(*goal) for _, (goal,) in hidden}
            near = sorted((ways[cell][0], cell) for cell in cells if cell in ways)[:TRIED]
            found += [self._bends((x, y), cell, ways) for _, cell in near]

        def cost(option):
            length, way = option
            turn = abs(wrap(math.atan2(way[0][1] - y, way[0][0] - x) - heading))
            return length <= 0.15, (length / DRIVE_SPEED + turn / TURN_SPEED
                                    if rule == 'soonest' else length)
        return min(found, key=cost)[1] if found else []

    def _bends(self, start, cell, ways):
        """Shorten a way to its bends. Return its length and the points."""
        points = []
        while ways[cell][1] is not None:
            points.insert(0, self.middle(cell))
            cell = ways[cell][1]
        bends, here = [], start
        while points:
            far = max((k for k, p in enumerate(points) if self.clear(here, p)), default=0)
            bends.append(points[far])
            here, points = points[far], points[far + 1:]
        length = sum(math.dist(a, b) for a, b in zip([start, *bends], bends))
        return length, bends

    def covered(self):
        return sum(row.count(1) for row in self.cells)

    def rows(self):
        return [''.join(map(str, row)) for row in self.cells]


# --- recording ---------------------------------------------------------------

class Recording:
    """
    One folder per run. Every time is time.monotonic() of this computer.

    Bluetooth and network addresses are left out, so that a recording can be shared. The raw
    packets still hold the level of the robot's microphone, about 25 times a second.
    """

    FILES = ('packets', 'commands', 'decisions', 'events', 'snapshots', 'phone_pose', 'tags')

    def __init__(self, parent, about):
        now = datetime.datetime.now()
        self.folder = Path(parent) / f'{now:%Y%m%d-%H%M%S}-explore'
        self.folder.mkdir(parents=True)
        self.failed = None               # why recording broke; ends the run
        self._lock = threading.Lock()
        self._files = {name: open(self.folder / f'{name}.jsonl', 'w', encoding='utf-8')
                       for name in self.FILES}
        source = self.folder / 'source'
        shutil.copytree(Path(protocol.__file__).parent, source / 'wonder_dash_driver',
                        ignore=shutil.ignore_patterns('__pycache__'))
        for name in ('explorer.py', 'page.html', 'phone_map.py', 'tags.py'):
            shutil.copy(HERE / name, source / name)
        self.about = dict(
            about, prepared=now.isoformat(), python=sys.version,
            wall_minus_monotonic_s=time.time() - time.monotonic(),
            source_sha256={str(p.relative_to(source)): hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in sorted(source.rglob('*')) if p.is_file()})
        self.save('meta', self.about)
        self.save('truth', {
            'note': 'Fill in by hand. Metres from the start cross to the centre of the robot '
                    'after the run.',
            'ahead_m': None, 'left_m': None, 'measured_by': None, 'floor_surface': None,
            'video': None, 'remarks': None})

    @staticmethod
    def _text(data, indent=None):
        return ADDRESS.sub('<address>', json.dumps(data, indent=indent, ensure_ascii=False))

    def save(self, name, data):
        (self.folder / f'{name}.json').write_text(self._text(data, 1), encoding='utf-8')

    def log(self, name, t, **row):
        """Never raises: a full disk must not keep a stop command from being sent."""
        try:
            with self._lock:
                if self._files:
                    self._files[name].write(self._text({'t': round(t, 4), **row}) + '\n')
        except Exception as error:
            self.failed = f'{type(error).__name__}: {error}'

    def flush(self):
        try:
            with self._lock:
                for file in self._files.values():
                    file.flush()
        except Exception as error:
            self.failed = f'{type(error).__name__}: {error}'

    def close(self):
        with self._lock:
            files, self._files = self._files, {}
        for file in files.values():
            try:
                file.close()
            except OSError as error:
                self.failed = f'{type(error).__name__}: {error}'


# --- robot -------------------------------------------------------------------

class Robot:
    """The link to the robot, with everything recorded, and the checks that end a run."""

    PERIODS = (4.096, 4.096, 65.536)     # the robot's x, y and heading wrap at these

    def __init__(self, link, recording, state, stop_asked):
        self.link, self.recording, self.state = link, recording, state
        self.stop_asked = stop_asked
        self.raw = None                  # latest raw x, y, heading
        self.ticks = None
        self.heard = time.monotonic()    # when the last robot packet came
        self.driving_since = None        # first of the drive commands still going on
        self.doing = 'standing'          # what the last command asked for
        self.recent = deque()            # last 1.5 s: (time, heading minus wheels, ticks rolled)

    def drive(self, linear, angular):
        packet = protocol.encode_velocity(linear, angular, **SCALES)
        self.recording.log('commands', time.monotonic(), lin=round(linear, 4),
                           ang=round(angular, 4), data=packet.hex(),
                           connected=self.link.connected)    # if not, the link drops it
        self.link.set_velocity(packet)
        if (linear, angular) != (0, 0):  # kept after a stop: says what a bump interrupted
            self.doing = 'driving' if linear else 'turning on the spot'
        if packet == protocol.STOP_PACKET:
            self.driving_since = None
        elif self.driving_since is None:
            self.driving_since = time.monotonic()

    def _record(self, event):
        extra = {}
        if event.kind is EventKind.DISCONNECTED:
            extra['detail'] = event.data.decode(errors='replace') or self.link.detail
        elif event.data:
            extra['data'] = event.data.hex()
        if event.took:
            extra['took'] = round(event.took, 4)
        self.recording.log('packets', event.stamp, kind=event.kind.value, **extra)

    def _hindered(self):
        """Return why something outside turned or holds the robot, or None if all is well."""
        last = self.recent[-1]
        if max(abs(last[1] - r[1]) for r in self.recent if last[0] - r[0] <= 1.0) > MAX_TWIST:
            return 'knocked: it turned without its wheels'
        if self.driving_since is not None:
            since = max(self.driving_since, self.recent[0][0])
            if last[0] - since > STUCK[0] - 0.1 and last[2] - self.recent[0][2] < STUCK[1]:
                return 'stuck: the wheels do not turn'
        return None

    def _take(self, stamp, sample):
        """Take in one sensor packet. Return the change in x, y, heading, and what is wrong."""
        raw, step, why = (sample.pose_x, sample.pose_y, sample.pose_theta), [0.0] * 3, None
        if self.raw is not None:
            for k, period in enumerate(self.PERIODS):
                step[k] = math.remainder(raw[k] - self.raw[k], period)
        jump = math.hypot(step[0], step[1])
        if jump > MAX_STEP:
            why = f'position jumped {jump:.2f} m between packets'
        ticks = (sample.left_ticks, sample.right_ticks)
        left, right = ((b - a + 32768) % 65536 - 32768
                       for a, b in zip(self.ticks or ticks, ticks))
        _, twist, rolled = self.recent[-1] if self.recent else (0, 0.0, 0)
        self.recent.append((stamp, twist + step[2] - (right - left) * TURN_PER_TICK,
                            rolled + abs(left) + abs(right)))
        while stamp - self.recent[0][0] > STUCK[0]:
            self.recent.popleft()
        self.raw, self.ticks, self.heard = raw, ticks, stamp
        return step, why or self._hindered()

    def sense(self, check=True):
        """
        Read and record what came in.

        Returns [(sample, change in raw x, y, heading)]. With ``check``, raises RunEnded if
        something is wrong.
        """
        events, samples, problems = self.link.poll(time.monotonic()), [], []
        for event in events:             # record all of it before anything can end the run
            self._record(event)
        for event in events:
            if event.kind is EventKind.DISCONNECTED:
                problems.append('Bluetooth dropped')
            elif event.kind is EventKind.DOT:
                flags = protocol.decode_dot(event.data)
                if flags.picked_up:
                    problems.append('robot was lifted')
                if flags.bump_stall:
                    problems.append('the robot reported a bump or stall')
            elif event.kind is EventKind.DASH:
                sample = protocol.decode_dash(event.data)
                step, why = self._take(event.stamp, sample)
                samples.append((sample, step))
                if why:
                    problems.append(why)
        if time.monotonic() - self.heard > MAX_SILENCE:
            problems.append(f'no robot packet for {MAX_SILENCE} s')
        if self.recording.failed:
            problems.append(f'recording failed: {self.recording.failed}')
        if self.raw:
            self.state['raw_heading_deg'] = round(math.degrees(wrap(self.raw[2])), 1)
        if check and self.stop_asked.is_set():
            raise RunEnded('stopped by hand')
        if check and problems:
            raise RunEnded(problems[0])
        return samples

    def settle(self):
        """Connect and stand still until the connection has held for SETTLE seconds."""
        self.link.start()
        begun, since = time.monotonic(), None
        while since is None or time.monotonic() - since < SETTLE:
            if self.stop_asked.is_set():
                raise RunEnded('stopped by hand')
            if time.monotonic() - begun > 60:
                raise RunEnded(f'no steady connection: {self.link.detail}')
            self.drive(0, 0)
            samples = self.sense(check=False)
            fresh = time.monotonic() - self.heard < MAX_SILENCE
            if not (self.link.connected and fresh):
                since = None
            elif since is None and samples:
                since = time.monotonic()
            time.sleep(0.05)

    def turn_to(self, heading, check):
        """Turn on the spot to a raw heading. ``check`` may end the run at any time."""
        begun = time.monotonic()
        while True:
            self.sense()
            check()
            error = wrap(heading - self.raw[2])
            if abs(error) < math.radians(6):       # it rolls on for 3 to 5 degrees
                return
            if time.monotonic() - begun > 30:
                raise RunEnded('could not turn to the start heading')
            self.drive(0, math.copysign(max(0.3, min(TURN, 1.8 * abs(error))), error))
            time.sleep(0.05)

    def stop(self):
        """
        Send stop until fresh packets show both wheels still for 0.5 s. Return whether they did.

        After a drop the link reconnects by itself and sends a stop first, so this stays for up to
        60 s.
        """
        begun, since, still = time.monotonic(), None, None
        while time.monotonic() - begun < 60:
            self.drive(0, 0)
            self.sense(check=False)
            now = time.monotonic()
            unreachable = (self.ticks is None or not self.link.connected
                           or now - self.heard > MAX_SILENCE)
            if unreachable:
                since = still = None
            elif still is None or max(abs(a - b) for a, b in zip(still, self.ticks)) > 2:
                since, still = now, self.ticks
            elif now - since > 0.5:
                return True
            if unreachable or now - begun > 1.5:
                self.state['alert'] = 'PICK UP THE ROBOT AND HOLD IT: not sure it has stopped'
            time.sleep(0.05)
        return False


# --- exploring ---------------------------------------------------------------

class Track:
    """Path length, gain and revisits, from the position twice a second."""

    NEAR, AWAY = 0.15, 0.30              # m
    MIN_PATH, MIN_TIME = 1.0, 20.0       # m, s

    def __init__(self, recording):
        self.recording = recording
        self.points, self.path, self.gains, self.revisits = [], 0.0, [], 0
        self.armed, self.last = True, None

    def add(self, t, here, goal, phone):
        """Take a position. ``goal`` is None unless the robot is on its way to one."""
        if self.points:
            self.path += math.dist(here, self.points[-1][2])
        if goal and self.last and self.last[1] == goal and math.dist(here, self.last[0]) > 0.03:
            was = self.last[0]           # metres closer to the goal per metre driven
            self.gains.append((math.dist(was, goal) - math.dist(here, goal))
                              / math.dist(here, was))
        self.last = (here, goal) if goal else None
        self._look_for_revisit(t, here, phone)
        self.points.append((t, self.path, here, phone))

    def _look_for_revisit(self, t, here, phone):
        old = [q for q in self.points
               if t - q[0] > self.MIN_TIME and self.path - q[1] > self.MIN_PATH]
        q = min(old, key=lambda q: math.dist(here, q[2]), default=None)
        gap = math.dist(here, q[2]) if q else math.inf
        if self.armed and gap < self.NEAR:
            self.revisits += 1           # only odometry says so: this is not a loop closure
            self.recording.log(
                'events', t, type='revisit', t_old=q[0], odom_gap_m=round(gap, 3),
                path_between_m=round(self.path - q[1], 3),
                phone_gap_m=round(math.dist(phone, q[3]), 3) if phone and q[3] else None)
        self.armed = gap > self.AWAY or (self.armed and gap >= self.NEAR)

    def finish(self, here):
        """Add the last piece of path, up to half a second."""
        if self.points:
            self.path += math.dist(here, self.points[-1][2])


class Explorer:
    """One run, from Prepare to the summary. The web page reads ``state``."""

    def __init__(self, args, link):
        self.args, self.link = args, link
        self.grid = Grid(args.floor)
        self.lock = threading.Lock()
        self.stop_asked, self.start_asked = threading.Event(), threading.Event()
        self.recording = self.robot = self.track = self.worker = None
        self.sight = Sight(args.tags or {}, self.grid.bound, CELL)
        self.path, self.phone_path = [], []
        self.posed_at = self.looked_at = self.pose_ns = None     # newest from phone and camera
        self.state = {
            'stage': 'idle', 'status': 'press Prepare', 'alert': '', 'phase': '',
            'x': 0.0, 'y': 0.0, 'heading': 0.0, 'raw_heading_deg': None, 'infrared': [0, 0, 0],
            'goal': None, 'covered': 0, 'revisits': 0, 'bound': self.grid.bound,
            'phone_status': 'not connected' if args.phone else 'none', 'phone': None,
            'phone_tracking': None, 'phone_turn_deg': None, 'phone_gap_m': None,
            'camera_status': 'searching for tags' if args.tags else 'not used', 'tags': [],
            'looked_at': None}

    def about(self):
        a = self.args
        return {
            'kind': 'exploration', 'robot': 'simulated' if a.fake else 'real',
            'goal_rule': a.goals, 'prediction': a.prediction, 'floor_m': a.floor,
            'bound_m': self.grid.bound, 'limit_m': self.grid.limit, 'max_seconds': a.seconds,
            'start_heading_target_deg': a.start_heading, 'phone': bool(a.phone),
            'tags': a.tags, 'avoid': a.avoid, 'clearance_m': CLEARANCE,
            'cell_m': CELL, 'speed_asked_mps': SPEED, 'turn_asked_radps': TURN, 'scales': SCALES,
            'ir_obstacle': IR_OBSTACLE, 'ir_avoid': IR_AVOID, 'drive_speed_mps': DRIVE_SPEED,
            'turn_speed_radps': TURN_SPEED, 'settle_s': SETTLE, 'max_silence_s': MAX_SILENCE,
            'max_step_m': MAX_STEP, 'max_twist_deg': round(math.degrees(MAX_TWIST)),
            'stuck_s_ticks': STUCK}

    # --- phone, in a thread of its own ---

    def follow_phone(self):
        """Record what iMuninn sends."""
        try:
            import imuninn
            device = imuninn.connect(self.args.phone, timeout=10)
            device.subscribe(['ar_pose'])
            device.start()
            for stream, frame in device.iter(timeout=3600):
                if stream == 'ar_pose':
                    self.take_phone(frame.world_tf_device, int(frame.tracking),
                                    int(frame.device_time_ns))
            status = 'stopped sending'
        except Exception as error:
            status = f'unavailable: {type(error).__name__}: {error}'
        with self.lock:
            self.state['phone_status'] = status

    def take_phone(self, pose, tracking, device_time_ns):
        """Take one 4 x 4 pose. In iMuninn's world, z points up; the camera looks along -z."""
        point = float(pose[0, 3]), float(pose[1, 3])
        if self.recording:
            self.recording.log(
                'phone_pose', time.monotonic(), device_time_ns=device_time_ns, tracking=tracking,
                world_tf_device=[[round(float(v), 5) for v in row] for row in pose])
        with self.lock:
            self.state.update(phone_tracking=tracking, phone_status='recording')
            if tracking == Sight.TRACKED:
                self.posed_at, self.pose_ns = time.monotonic(), device_time_ns
            if self.state['stage'] != 'exploring':
                return
            self.state['phone'] = point
            self.phone_path.append(point)
            events = self.sight.phone(device_time_ns / 1e9, point, math.atan2(
                -float(pose[1, 2]), -float(pose[0, 2])), tracking)
        self.note(events)

    # --- tags, found by a process of its own ---

    def follow_tags(self):
        """Take in what tags.py finds in the phone's pictures."""
        try:
            import multiprocessing
            import tags
            context = multiprocessing.get_context('spawn')
            found = context.Queue(maxsize=20)
            context.Process(target=tags.watch, args=(self.args.phone, self.args.tags, found),
                            daemon=True).start()
            while True:
                look = found.get()
                if 'error' in look:
                    raise RuntimeError(look['error'])
                self.take_look(look)
        except Exception as error:
            with self.lock:
                self.state['camera_status'] = f'unavailable: {type(error).__name__}: {error}'

    def take_look(self, look):
        """Take what was found in one picture."""
        if self.recording:
            self.recording.log('tags', time.monotonic(), **look)
        with self.lock:
            if look['tracking'] == Sight.TRACKED and self.pose_ns is not None:
                behind = (self.pose_ns - look['device_time_ns']) / 1e9
                if behind < CAMERA_SILENCE:      # a search that lags is no help
                    self.looked_at = time.monotonic()
            if self.state['stage'] != 'exploring':
                return
            events = self.sight.look(look)
            self.state['camera_status'] = f'{self.sight.looks} pictures searched'
        self.note(events)

    def camera_problem(self):
        """Return why obstacles would be missed now, or None. Ends a run with --avoid."""
        now, state = time.monotonic(), self.state
        with self.lock:
            if self.sight.fit.lost:
                return 'the phone contradicts the wheels, so obstacles cannot be placed'
            for what, when, status in (
                    ('position from the phone', self.posed_at, state['phone_status']),
                    ('picture searched for tags', self.looked_at, state['camera_status'])):
                if when is None or now - when > CAMERA_SILENCE:
                    return f'no {what} for {CAMERA_SILENCE:.0f} s ({status})'
        return None

    def note(self, events):
        for event in events:
            self.recording.log('events', time.monotonic(), **event)

    # --- the run ---

    def run(self):
        """Carry out one run. The robot is stopped at the end, whatever happens."""
        state, began, reason = self.state, None, 'unknown'
        try:                             # no recording, no run
            self.recording = Recording(self.args.out, self.about())
        except Exception as error:
            state.update(stage='done', status=f'cannot start: {type(error).__name__}: {error}')
            return
        self.robot = Robot(self.link, self.recording, state, self.stop_asked)
        self.track = Track(self.recording)
        try:
            self.prepare()
            began = time.monotonic()
            self.recording.about.update(
                started=datetime.datetime.now().isoformat(), started_t=began,
                start_raw=self.robot.raw,
                start_heading_deg=round(math.degrees(wrap(self.robot.raw[2])), 2))
            self.recording.save('meta', self.recording.about)
            state.update(stage='exploring', status='exploring')
            self.explore(began)
        except RunEnded as end:
            reason = str(end)
        except Exception as error:
            reason = f'program error: {type(error).__name__}: {error}'
        self.finish(began, reason)

    def prepare(self):
        """Connect, turn to the start heading, and wait for Start."""
        target = math.radians(self.args.start_heading)
        self.state.update(stage='preparing', status='connecting, then standing still for 3 s')
        self.robot.settle()
        if self.args.avoid:
            self.wait_for_camera()
        self.state['status'] = 'turning to the start heading'
        self.robot.turn_to(target, self.check_camera)
        if not self.robot.stop():
            raise RunEnded('robot did not stop after the turn')
        self.state.update(stage='ready', alert='', status='READY. Mark the start with tape, '
                          'step back, press Start')
        while not self.start_asked.is_set():
            self.robot.sense()
            self.robot.drive(0, 0)
            time.sleep(0.05)
        off = wrap(self.robot.raw[2] - target)
        if abs(off) > START_TOLERANCE:
            raise RunEnded(f'start heading is {math.degrees(off):+.0f} deg off')

    def check_camera(self):
        """End the run if --avoid is on and the camera does not work."""
        if self.args.avoid and (problem := self.camera_problem()):
            raise RunEnded(problem)

    def wait_for_camera(self):
        """Stand still until pictures are searched. Without them --avoid sees nothing."""
        began = time.monotonic()
        while problem := self.camera_problem():
            if time.monotonic() - began > CAMERA_WAIT:
                raise RunEnded(problem)
            self.state['status'] = f'waiting for the camera: {problem}'
            self.robot.sense()
            self.robot.drive(0, 0)
            time.sleep(0.05)

    def explore(self, began):
        """Choose a goal, drive there, repeat, until RunEnded."""
        state, grid, robot = self.state, self.grid, self.robot
        x, y, heading = 0.0, 0.0, robot.raw[2]
        goal, way, goal_since, last_snapshot, avoiding = None, [], 0.0, 0.0, False
        grid.mark(x, y, 1, reach=2)
        while True:
            now = time.monotonic()
            for sample, step in robot.sense():
                # x and y are along the robot's own axes, so the heading must be the robot's own
                # too. Counted from the start, it makes the robot drive away from its goals.
                x, y, heading = x + step[0], y + step[1], heading + step[2]
                with self.lock:
                    self.sight.robot(x, y, heading)
                    state.update(x=x, y=y, heading=heading, infrared=list(sample.reflectance))
                    self.path.append([x, y])
                grid.mark(x, y, 1, reach=2)
                if max(sample.reflectance[:2]) > IR_OBSTACLE:
                    grid.mark(x + 0.22 * math.cos(heading), y + 0.22 * math.sin(heading), 2,
                              reach=1)
            if max(abs(x), abs(y)) > grid.limit:
                raise RunEnded('left the allowed area')
            if now - began > self.args.seconds:
                raise RunEnded('time limit')
            self.check_camera()

            with self.lock:
                grid.discs = self.sight.discs()
            if len(way) > 1 and math.dist(way[0], (x, y)) < REACHED:
                way.pop(0)
            why = None
            if goal is None:
                why = 'no goal'
            elif math.dist(goal, (x, y)) < REACHED:
                why = 'reached'
            elif now - goal_since > 25:
                why = 'took over 25 s'
            elif self.args.avoid and not grid.clear((x, y), way[0]):
                why = 'obstacle in the way'
            if why:
                if self.args.avoid:
                    way = grid.choose_way(x, y, heading, self.args.goals)
                    goal = way[-1] if way else None
                else:
                    goal = grid.choose_goal(x, y, heading, self.args.goals)
                    way = [goal]
                goal_since = now
                with self.lock:
                    state['goal'] = goal
                bends = {'by_way_of': way[:-1]} if len(way) > 1 else {}
                self.recording.log('events', now, type='goal', goal=goal, why=why, **bends)
                if goal is None:
                    raise RunEnded('no frontier left')
            aim, distance = way[0], math.dist(way[0], (x, y))
            error = wrap(math.atan2(aim[1] - y, aim[0] - x) - heading)
            if max(state['infrared'][:2]) > IR_AVOID:
                if not avoiding:
                    self.recording.log('events', now, type='avoid', infrared=state['infrared'])
                phase, because, avoiding, goal = 'AVOID', 'something close ahead', True, None
                linear, angular = -0.08, 0.9
            else:
                phase, avoiding = 'GO', False
                because = 'driving' if abs(error) < 0.5 else 'turning on the spot'
                linear = SPEED if abs(error) < 0.5 else 0.0
                angular = max(-TURN, min(TURN, 1.8 * error))
            robot.drive(linear, angular)
            with self.lock:
                state['phase'] = f'{phase}: {because}'
            self.recording.log(
                'decisions', now, x=round(x, 4), y=round(y, 4), heading=round(heading, 4),
                goal=aim, distance=round(distance, 4), error=round(error, 4), phase=phase,
                why=f'new goal: {why}' if why else because,
                lin=linear, ang=round(angular, 4))
            if now - last_snapshot > 0.5:
                last_snapshot = now
                self.snapshot(now, x, y, heading, goal and aim, phase)
            time.sleep(0.05)

    def snapshot(self, now, x, y, heading, goal, phase):
        """Record the whole map and update the measures, twice a second."""
        state, sight = self.state, self.sight
        with self.lock:
            phone, placed, fit = state['phone'], None, sight.fit
            if phone and fit.turn is not None:
                placed = fit.to_robot(complex(*phone)) - fit.mount * cmath.exp(1j * heading)
                placed = [round(placed.real, 4), round(placed.imag, 4)]
                state['phone_turn_deg'] = round(math.degrees(cmath.phase(fit.turn)), 1)
            state.update(covered=self.grid.covered(), tags=sight.discs(),
                         looked_at=sight.rows() if self.args.tags else None,
                         phone_gap_m=round(sight.gap, 3) if sight.gap is not None else None)
        self.track.add(now, (x, y), goal if phase == 'GO' else None, phone)
        state['revisits'] = self.track.revisits
        self.recording.log(
            'snapshots', now, x=x, y=y, heading=heading, phase=phase, goal=goal,
            infrared=state['infrared'], covered=state['covered'], phone=phone,
            phone_placed=placed, phone_gap_m=state['phone_gap_m'],
            phone_turn_deg=state['phone_turn_deg'], tags=state['tags'],
            looked_at=state['looked_at'], grid=self.grid.rows())
        self.recording.flush()

    def finish(self, began, reason):
        """Stop the robot, then write the summary."""
        state, robot, ended = self.state, self.robot, time.monotonic()
        state.update(stage='stopping', phase='STOP', status=f'stopping: {reason}')
        self.recording.log(
            'events', ended, type='end', reason=reason, x=round(state['x'], 3),
            y=round(state['y'], 3), heading=round(state['heading'], 3),
            infrared=state['infrared'], doing=robot.doing)
        try:
            stopped = robot.stop() if robot.raw else None
        except Exception as error:
            stopped = False
            reason += f'; then while stopping: {type(error).__name__}: {error}'
        self.link.close()
        self.track.finish((state['x'], state['y']))
        self.recording.close()
        gain, covered = middle(self.track.gains), self.grid.covered() if began else 0
        with self.lock:                      # a picture may still be on its way in
            seen = self.sight.report() if self.args.tags else None
        try:
            self.recording.save('summary', {
                'reason': reason, 'explored_s': round(ended - began, 2) if began else 0.0,
                'stop_confirmed': stopped, 'gain': None if gain is None else round(gain, 3),
                'path_m': round(self.track.path, 3), 'covered_cells': covered,
                'covered_m2': round(covered * CELL * CELL, 3),
                'final_xy': [state['x'], state['y']], 'revisits': self.track.revisits,
                'loop_closures': 0, 'phone': state['phone_status'],
                'phone_turn_deg': state['phone_turn_deg'], 'phone_gap_m': state['phone_gap_m'],
                'recording_failed': self.recording.failed,
                'sight': seen, 'grid': self.grid.rows()})
        except OSError as error:
            reason += f'; summary not saved: {error}'
        unsure = stopped is False
        state.update(
            stage='done', status=f'ended: {reason}. Measure before you move the robot. Restart '
                                 'this program for another run',
            alert='STOP NOT CONFIRMED: pick up the robot and switch it off' if unsure else '')
        print(f'{state["status"]}\n{state["alert"]}\n{self.recording.folder}', flush=True)

    # --- the web page ---

    def press(self, button):
        """Carry out a button press. Return what to tell the browser."""
        with self.lock:
            if button == 'stop':
                self.stop_asked.set()
            elif button == 'prepare' and self.worker is None:
                self.worker = threading.Thread(target=self.run)
                self.worker.start()
            elif button == 'start' and self.state['stage'] == 'ready':
                self.start_asked.set()
            else:
                return f'not now: {self.state["stage"]}'
        return 'ok'

    def page_state(self):
        """Return what the page draws, with the phone's path moved onto the robot's map."""
        with self.lock:
            fit, phone = self.sight.fit, []
            if fit.turn is not None:
                spots = [fit.to_robot(complex(*p)) for p in self.phone_path[::10]]
                phone = [[round(p.real, 4), round(p.imag, 4)] for p in spots]
            return json.dumps(dict(self.state, grid=self.grid.rows(), path=self.path[::5],
                                   phone_path=phone))


def make_server(explorer, listen, port):
    """Serve the page. Buttons need a header that other web sites cannot send."""
    class Handler(BaseHTTPRequestHandler):

        def log_message(self, *args):
            pass

        def answer(self, code, body, kind='text/plain'):
            body = body.encode()
            self.send_response(code)
            self.send_header('Content-Type', f'{kind}; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802
            if self.path == '/':
                self.answer(200, (HERE / 'page.html').read_text(encoding='utf-8'), 'text/html')
            elif self.path == '/state':
                self.answer(200, explorer.page_state(), 'application/json')
            else:
                self.answer(404, 'not found')

        def do_POST(self):  # noqa: N802
            if self.headers.get('X-Explorer') != '1':
                self.answer(403, 'use the buttons on the page')
            elif self.path in ('/prepare', '/start', '/stop'):
                self.answer(200, explorer.press(self.path[1:]))
            else:
                self.answer(404, 'not found')

    return ThreadingHTTPServer((listen, port), Handler)


def parse(argv=None):
    parser = argparse.ArgumentParser(
        description='Let a Dash robot explore a small floor and record it.')
    add = parser.add_argument
    add('--floor', type=float, required=True, metavar='METRES',
        help='shorter side of the clear floor, measured with a tape; 1.8 to 4')
    add('--fake', action='store_true', help='use the simulated robot; nothing moves')
    add('--goals', choices=('nearest', 'soonest'), default='nearest',
        help="how to choose the next goal. Earlier versions of this program ran 'nearest' on a "
             "real robot; 'soonest' counts the time to turn and has only been simulated "
             '(default: %(default)s)')
    add('--address', default='', help='Bluetooth address of the robot (default: the first found)')
    add('--phone', metavar='ADDRESS', help='network address of a phone that runs iMuninn; '
        'recorded, never used for steering without --avoid')
    add('--tags', metavar='FILE', help='tags.json: find printed AprilTags in the pictures of the '
        'phone and draw them as obstacles; needs --phone. See tags.py')
    add('--avoid', action='store_true', help='also drive around obstacles with a tag. Only '
        'simulated so far. Obstacles without a tag are still not seen')
    add('--out', default='runs', metavar='FOLDER', help='where to record (default: ./runs)')
    add('--seconds', type=float, default=90.0, help='time limit, at most 300 (default: 90)')
    add('--start-heading', type=float, default=180.0, metavar='DEGREES',
        help="turn to this heading of the robot's own before the start (default: 180)")
    add('--prediction', help='what you expect; stored with the recording')
    add('--listen', default='127.0.0.1', metavar='ADDRESS',
        help='who can open the page (default: only this computer). 0.0.0.0 lets everyone on '
             'your network drive the robot')
    add('--port', type=int, default=8770)
    args = parser.parse_args(argv)
    if not 1.8 <= args.floor <= 4.0:
        parser.error('--floor must be 1.8 to 4')
    if not 0 < args.seconds <= 300:
        parser.error('--seconds must be more than 0 and at most 300')
    if not -360 <= args.start_heading <= 360:
        parser.error('--start-heading must be -360 to 360')
    if not 0 <= args.port <= 65535:
        parser.error('--port must be 0 to 65535')
    if args.avoid and not args.tags:
        parser.error('--avoid needs --tags')
    if args.tags:
        if not args.phone:
            parser.error('--tags needs --phone')
        try:
            import tags                  # only here, because it needs OpenCV
            args.tags = tags.load_tags(args.tags)
        except (ImportError, OSError, ValueError) as error:
            parser.error(f'--tags: {error}')
    return args


def make_link(args):
    """Return the link to the robot, or a simulated robot on an endless floor."""
    return FakeDash(latency=0.3) if args.fake else BleLink(args.address)


def main():
    args = parse()
    try:
        link = make_link(args)
    except ImportError as error:
        sys.exit(f'{error}. Install it with: pip install bleak')
    explorer = Explorer(args, link)
    grid = explorer.grid
    print(f'floor {grid.floor} m, map +-{grid.bound} m, stops at {grid.limit} m')

    def leave(*_):
        raise KeyboardInterrupt

    signals = [getattr(signal, name) for name in ('SIGINT', 'SIGTERM', 'SIGHUP')
               if hasattr(signal, name)]
    # SIGHUP: the terminal was closed. SIGINT too, as a program started by a script in the
    # background would ignore it otherwise.
    for number in signals:
        signal.signal(number, leave)
    try:
        server = make_server(explorer, args.listen, args.port)
    except OSError as error:
        sys.exit(f'cannot open the page at {args.listen}:{args.port}: {error.strerror}. Is '
                 'another explorer.py still running? Otherwise choose another --port')
    if args.phone:
        threading.Thread(target=explorer.follow_phone, daemon=True).start()
    if args.tags:
        threading.Thread(target=explorer.follow_tags, daemon=True).start()
    print(f'open http://{args.listen}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        for number in signals:           # a second Ctrl-C must not leave the robot driving
            signal.signal(number, signal.SIG_IGN)
        print('stopping the robot, please wait', flush=True)
        explorer.stop_asked.set()
        if explorer.worker:
            explorer.worker.join()


if __name__ == '__main__':
    main()
