"""
Put what the phone sees on the robot's map: its own track, printed tags, and where it has looked.

Plain geometry, without a camera, a phone or any package. tags.py finds the tags in the pictures.

Three sets of axes meet here. The robot's map starts where the run starts. The phone's world starts
where its app started, and its direction is new every time. The camera sees everything from itself.
Positions on the floor are complex numbers, x + iy: multiplying by exp(ia) turns by the angle a.
"""
import cmath
import math
from statistics import median


class AxesFit:
    """
    Finds how the phone's world lies against the robot's map, while driving.

    The phone sits at ``mount`` on the robot, so for a robot at p with heading h the phone is at
    q = offset + turn * (p + mount * exp(ih)). Offset, turn and mount come from least squares over
    all readings. Until the robot has driven, turn is not visible in the positions; then it comes
    from the direction of the camera, which should point ahead to within a few degrees.
    """

    EXPECTED = math.radians(6)    # how far from straight ahead the camera may point; a guess
    NOISE = 0.015                 # m, usual disagreement of phone and wheels
    STEP, SWING = 0.02, 0.17      # m or rad between two readings that count
    DRIVEN = 0.20                 # m of driving before the fit is used
    MOST = 0.12                   # m; at most 0.08 apart in the recorded run of 2026-12-26
    LOST = 2.0                    # s of disagreement after which the phone is not believed

    def __init__(self):
        self.sums = [[0j] * 4 for _ in range(3)]     # normal equations for offset, turn, mount
        self.count, self.direction, self.driven = 0, 0j, 0.0
        self.last = self.bad_since = self.lost = None
        self.offset = self.mount = self.turn = None

    @property
    def ready(self):
        return self.driven >= self.DRIVEN

    def add(self, t, here, heading, phone, azimuth):
        """
        Take a reading: robot at ``here``, phone at ``phone`` with its camera towards ``azimuth``.

        Returns the distance between where the phone is and where it should be, or None.
        """
        gap = None
        if self.turn is not None:
            gap = abs(self.to_robot(phone) - here - self.mount * cmath.exp(1j * heading))
        if self.ready and gap > self.MOST:       # do not let a phone that jumped bend the fit
            self.bad_since = self.bad_since or t
            if t - self.bad_since > self.LOST:
                self.lost = self.lost or t
            return gap
        self.bad_since = None
        if self.last:
            moved, turned = abs(here - self.last[0]), abs(heading - self.last[1])
            if moved < self.STEP and turned < self.SWING:
                return gap
            self.driven += moved if turned < self.SWING else 0.0
        self.last = here, heading
        self.count += 1
        self.direction += cmath.exp(1j * (azimuth - heading))
        row = 1.0, here, cmath.exp(1j * heading), phone
        for i in range(3):
            for j in range(4):
                self.sums[i][j] += complex(row[i]).conjugate() * row[j]
        self._solve()
        return gap

    def _solve(self):
        ahead = self.direction / abs(self.direction)
        weight = (self.NOISE / self.EXPECTED) ** 2
        rows = [list(row) for row in self.sums]
        rows[1][1] += weight                     # turn is near the direction of the camera ...
        rows[1][3] += weight * ahead
        rows[2][2] += 1e-3 * self.count          # ... and the phone is near the middle
        turn = solve(rows)[1]
        self.turn = turn / abs(turn)             # no scale: both measure in metres
        rest = [[rows[i][0], rows[i][2], rows[i][3] - rows[i][1] * self.turn] for i in (0, 2)]
        self.offset, mount = solve(rest)
        self.mount = mount / self.turn

    @property
    def camera_yaw(self):
        """Return how far left of straight ahead the camera points, in radians."""
        return cmath.phase(self.direction / self.turn)

    def to_robot(self, point):
        """Turn a place in the phone's world into one on the robot's map."""
        return (point - self.offset) / self.turn


def solve(rows):
    """Solve a small set of linear equations, given as rows with the right side last."""
    rows, n = [list(row) for row in rows], len(rows)
    for k in range(n):
        best = max(range(k, n), key=lambda i: abs(rows[i][k]))
        rows[k], rows[best] = rows[best], rows[k]
        for i in range(n):
            if i != k:
                factor = rows[i][k] / rows[k][k]
                rows[i] = [a - factor * b for a, b in zip(rows[i], rows[k])]
    return [rows[k][n] / rows[k][k] for k in range(n)]


class TagMap:
    """
    Remembers where each tag stands, in the phone's world.

    Tags do not move. If a known tag turns up elsewhere, the phone's world has slipped, or somebody
    moved the tag. Both are reported, and neither can be told from the other here.
    """

    AGREE = 0.05          # m; so close must sightings be to each other
    NEEDED = 3            # sightings before a tag is believed
    MOVED = 0.10          # m; farther away than this it is somewhere else

    def __init__(self, tags):
        self.radius = {int(number): tag['radius_m'] for number, tag in tags.items()}
        self.seen = {number: [] for number in self.radius}     # places, newest last
        self.place, self.moved = {}, {}

    def add(self, number, point):
        """Take a sighting. Return 'new' or 'moved' if it changes what is known, else None."""
        if number not in self.radius:
            return None
        points = self.seen[number]
        points.append(point)
        latest = points[-self.NEEDED:]
        centre = complex(median(p.real for p in latest), median(p.imag for p in latest))
        if len(latest) < self.NEEDED or max(abs(p - centre) for p in latest) > self.AGREE:
            return None
        if number not in self.place:
            self.place[number] = centre
            return 'new'
        if abs(centre - self.place[number]) > self.MOVED:
            self.moved[number] = abs(centre - self.place[number])
            self.seen[number], self.place[number] = latest, centre
            return 'moved'
        near = points[-50:]
        self.place[number] = complex(median(p.real for p in near), median(p.imag for p in near))
        return None

    def discs(self, fit):
        """Return (x, y, radius, number) on the robot's map for each tag that is known."""
        found = []
        for number, place in sorted(self.place.items()):
            point = fit.to_robot(place)
            found.append((round(point.real, 3), round(point.imag, 3), self.radius[number], number))
        return found


class View:
    """
    What the camera can have seen: where a tag, had it stood there, would have been found.

    That is all this says. A place without a tag may still hold something without a tag.
    """

    PIXELS = 40           # least width of a tag in the picture
    SMEAR = 0.06          # see reach(); from drawn pictures, see docs/obstacles.md
    EDGE = math.radians(4)        # left out at both sides of the picture

    def __init__(self, focal, width, tag_m, exposure_s=1 / 60):
        self.half = math.atan(width / 2 / focal) - self.EDGE
        self.focal, self.tag_m, self.exposure_s = focal, tag_m, exposure_s

    def reach(self, turning):
        """
        Return how far away a tag is still found, in metres, at a turning speed in rad/s.

        While the robot turns, the picture smears by focal * turning * exposure pixels. Up to half
        of one of the 8 squares across a tag, the code can still be read, also at a slant of 45
        degrees. The focal length cancels.
        """
        still = self.focal * self.tag_m / self.PIXELS
        smear = abs(turning) * self.exposure_s
        return min(still, self.SMEAR * self.tag_m / smear) if smear else still

    def sees(self, camera, azimuth, point, turning, discs=()):
        """Return whether a tag at ``point`` would be found from ``camera``."""
        ray = point - camera
        far = abs(ray)
        if not self.tag_m < far < self.reach(turning):
            return False
        if abs(cmath.phase(ray * cmath.exp(-1j * azimuth))) > self.half:
            return False
        return not any(hides(camera, point, disc) for disc in discs)


def hides(camera, point, disc):
    """Return whether the obstacle stands between camera and point, and not at the point."""
    centre = complex(disc[0], disc[1])
    if abs(point - centre) <= disc[2]:
        return False
    return distance_to_line(centre, camera, point) < disc[2] * 0.7


def distance_to_line(point, a, b):
    """Return the distance of a point from the straight piece between a and b."""
    along = b - a
    if not along:
        return abs(point - a)
    part = ((point - a) * along.conjugate()).real / abs(along) ** 2
    return abs(point - a - max(0.0, min(1.0, part)) * along)


class Sight:
    """
    All that the phone adds to the robot's map. Used live by explorer.py and afterwards by tags.py.

    No clock of the robot takes part in placing a tag: a picture is placed by the phone's pose of
    the same moment, and the phone's world by the fit.
    """

    TRACKED = 3           # iMuninn's number for normal tracking
    EVERY = 0.1           # s between readings for the fit

    def __init__(self, tags, bound, cell):
        self.fit, self.map = AxesFit(), TagMap(tags)
        self.tag_m = min((tag['size_m'] for tag in tags.values()), default=0.1)
        self.bound, self.cell, self.count = bound, cell, round(2 * bound / cell)
        self.seen = set()                        # cells (column, row) the camera has looked at
        self.here = self.gap = None
        self.poses = []                          # (device time in s, azimuth) of the last second
        self.looks = 0

    def robot(self, x, y, heading):
        """Take the robot's newest position on its map."""
        self.here = complex(x, y), heading

    def phone(self, t, point, azimuth, tracking):
        """Take a pose of the phone, with its own time in seconds. Return a list of events."""
        self.poses = [p for p in self.poses if 0 < t - p[0] < 1.0] + [(t, azimuth)]
        if tracking != self.TRACKED or self.here is None or self.fit.lost:
            return []
        if len(self.poses) > 1 and int(t / self.EVERY) == int(self.poses[-2][0] / self.EVERY):
            return []
        self.gap = self.fit.add(t, *self.here, complex(*point), azimuth)
        if self.fit.lost:                        # from now on nothing on the map changes
            return [{'type': 'phone_lost', 'gap_m': round(self.gap, 3)}]
        return []

    def turning(self, t):
        """Return how fast the phone was turning at its time t, in rad/s."""
        near = [p for p in self.poses if abs(p[0] - t) < 0.12]
        if len(near) < 2:
            return math.inf                      # unknown: then nothing counts as looked at
        first, last = near[0], near[-1]
        return abs(math.remainder(last[1] - first[1], 2 * math.pi)) / (last[0] - first[0])

    def look(self, look):
        """Take what was found in one picture, see Pairs in tags.py. Return a list of events."""
        fit, t, events = self.fit, look['device_time_ns'] / 1e9, []
        if look['tracking'] != self.TRACKED or fit.turn is None or fit.lost:
            return events
        self.looks += 1
        turning = self.turning(t)
        view = View(look['focal'], look['width'], self.tag_m)
        for tag in look['tags']:
            if tag['pixels'] < View.PIXELS:
                continue
            what = self.map.add(tag['tag'], complex(*tag['world'][:2]))
            if what:
                event = {'type': f'tag_{what}', 'tag': tag['tag']}
                if what == 'moved':
                    event['by_m'] = round(self.map.moved[tag['tag']], 3)
                events.append(event)
        camera = fit.to_robot(complex(*look['camera'][:2]))
        azimuth, discs = look['azimuth'] - cmath.phase(fit.turn), self.discs()
        for i in range(self.count):
            for j in range(self.count):
                if (i, j) not in self.seen:
                    middle = complex((i + .5) * self.cell - self.bound,
                                     (j + .5) * self.cell - self.bound)
                    if view.sees(camera, azimuth, middle, turning, discs):
                        self.seen.add((i, j))
        return events

    def discs(self):
        """Return the obstacles on the robot's map as (x, y, radius, tag number)."""
        return self.map.discs(self.fit) if self.fit.turn is not None else []

    def share(self):
        """Return the part of the map that the camera has looked at, 0 to 1."""
        return len(self.seen) / self.count ** 2

    def rows(self):
        """Return the cells looked at, as rows of 0 and 1."""
        return [''.join('01'[(i, j) in self.seen] for i in range(self.count))
                for j in range(self.count)]

    def report(self):
        """Return the finished layer for a file."""
        fit = self.fit
        known = fit.turn is not None
        return {
            'pictures': self.looks, 'share_looked_at': round(self.share(), 3),
            'phone_lost': fit.lost is not None,
            'phone_turn_deg': round(math.degrees(cmath.phase(fit.turn)), 1) if known else None,
            'camera_yaw_deg': round(math.degrees(fit.camera_yaw), 1) if known else None,
            'phone_ahead_m': round(fit.mount.real, 3) if known else None,
            'phone_left_m': round(fit.mount.imag, 3) if known else None,
            'tags': [dict(zip(('x', 'y', 'radius_m', 'tag'), disc)) for disc in self.discs()],
            'looked_at': self.rows()}
