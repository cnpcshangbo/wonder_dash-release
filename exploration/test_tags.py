"""
Tests for tags.py with drawn pictures. They need OpenCV, but no phone and no iMuninn.

Drawn pictures are sharper and better lit than real ones. They show that the arithmetic is right,
not how far away a tag is found in a room.
"""
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
from types import ModuleType, SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'exploration'))

import explorer  # noqa: E402, I100
try:
    import cv2
    import numpy as np
    import tags
except ImportError:
    cv2 = None

# Not pytest.importorskip: with the pytest plugins of ROS 2 that skips the whole folder.
pytestmark = pytest.mark.skipif(cv2 is None, reason='needs OpenCV and NumPy')
TAGS = {'1': {'size_m': 0.10, 'radius_m': 0.12}, '2': {'size_m': 0.10, 'radius_m': 0.08}}
WIDTH, HEIGHT, FOCAL = 1920, 1440, 1500.0
LENS = SimpleNamespace(fx=FOCAL, fy=FOCAL, cx=WIDTH / 2, cy=HEIGHT / 2, width=WIDTH, height=HEIGHT)


def draw(number, place, slant=0.0, smear=1, damage=False):
    """Draw a 10 cm tag whose middle is at (right, down, ahead) metres from the camera."""
    family = cv2.aruco.getPredefinedDictionary(tags.FAMILY)
    paper = cv2.aruco.generateImageMarker(family, number, 800)
    if damage:                                   # one square of the code in the wrong colour
        paper[300:400, 300:400] = 255 - paper[300:400, 300:400]
    paper = cv2.copyMakeBorder(paper, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)
    half, c, s = 0.0625, math.cos(slant), math.sin(slant)
    corners = [(a * c + place[0], b + place[1], a * s + place[2])
               for a, b in ((-half, -half), (half, -half), (half, half), (-half, half))]
    seen = [(FOCAL * x / z + LENS.cx, FOCAL * y / z + LENS.cy) for x, y, z in corners]
    move = cv2.getPerspectiveTransform(
        np.float32([(0, 0), (1000, 0), (1000, 1000), (0, 1000)]), np.float32(seen))
    size = max(1, int(place[2] * 6))             # an even smaller picture needs smoothing first
    picture = cv2.warpPerspective(cv2.blur(paper, (size, size)), move, (WIDTH, HEIGHT),
                                  borderValue=110)
    return cv2.GaussianBlur(cv2.blur(picture, (smear, 1)), (0, 0), 0.8)


def find(picture):
    return tags.Finder(TAGS).look(picture, (LENS.fx, LENS.fy), (LENS.cx, LENS.cy))


# --- one picture -------------------------------------------------------------

@pytest.mark.parametrize('place, slant', [
    ((0.0, 0.0, 0.3), 0.0), ((0.3, 0.05, 1.0), 0.5), ((-0.5, -0.1, 1.5), -0.6),
    ((0.2, 0.1, 3.0), 0.2)])
def test_finds_a_tag_where_it_stands(place, slant):
    (number, pixels, found), = find(draw(2, place, slant))
    assert number == 2 and math.dist(found, place) < 0.01 + 0.015 * place[2]
    assert pixels == pytest.approx(FOCAL * 0.1 / place[2], rel=0.1)


def test_refuses_foreign_damaged_and_smeared_tags():
    place = (0.0, 0.0, 1.0)
    assert find(draw(2, place)) and not find(draw(7, place)) and not find(draw(2, place, 0, 25))
    assert not find(draw(2, place, damage=True)) and not find(np.full((1440, 1920), 90, np.uint8))


@pytest.mark.parametrize('turning', [0.2, 0.4, 0.7])
def test_reach_of_the_view_is_what_the_finder_reaches(turning):
    """Where the map says that a tag would have been found, a tag is found."""
    from phone_map import View
    far = View(FOCAL, WIDTH, 0.10).reach(turning)
    smear = max(1, round(FOCAL * turning / 60))
    for slant in (0.0, 0.5, -0.75):
        assert find(draw(1, (0.0, 0.0, 0.95 * far), slant, smear))
    assert not find(draw(1, (0.0, 0.0, 4 * far), smear=smear))


# --- the stream of the phone -------------------------------------------------

def facing(x, y, azimuth):
    """Return the 4 x 4 pose of a level camera: right, down and ahead in a world with z up."""
    c, s = math.cos(azimuth), math.sin(azimuth)
    return np.array([[s, 0, c, x], [-c, 0, s, y], [0, -1, 0, 0.2], [0, 0, 0, 1.0]])


def pose(t, camera, tracking=3):
    return SimpleNamespace(device_time_ns=int(t * 1e9), world_tf_camera=camera, tracking=tracking)


def frame(t, picture):
    return SimpleNamespace(header=SimpleNamespace(device_time_ns=int(t * 1e9)), intrinsics=LENS,
                           picture=picture)


@pytest.fixture
def plain(monkeypatch):
    """Pictures come without video compression, each at once."""
    monkeypatch.setattr(tags, 'Decoder', lambda: SimpleNamespace(take=lambda sample: [
        (sample.header.device_time_ns, sample.picture, sample.intrinsics)]))


def test_places_a_tag_in_the_world_of_the_phone(plain):
    """The camera stands at (2, 3) and looks along +y; the tag is 1 m ahead, 0.3 m to the right."""
    pairs, picture = tags.Pairs(TAGS), draw(1, (0.3, 0.05, 1.0))
    assert pairs.take('ar_pose', pose(5.0, facing(2, 3, math.pi / 2))) == []
    look, = pairs.take('rgb', frame(5.001, picture))
    tag, = look['tags']
    assert tag['tag'] == 1 and math.dist(tag['world'], (2.3, 4.0, 0.15)) < 0.02
    assert look['azimuth'] == pytest.approx(math.pi / 2, abs=1e-4)
    assert look['camera'] == [2.0, 3.0, 0.2]
    assert look['elevation'] == 0 and (look['focal'], look['width']) == (1500.0, 1920)
    json.dumps(look)


def test_takes_the_pose_of_the_same_moment(plain):
    """Poses may come before or after the picture. A picture without its pose is left out."""
    pairs, picture = tags.Pairs(TAGS), draw(1, (0.0, 0.0, 1.0))
    for k in range(10):
        pairs.take('ar_pose', pose(1 + k / 60, facing(k, 0, 0.0)))
    look, = pairs.take('rgb', frame(1 + 4 / 60, picture))
    assert look['camera'][0] == 4
    assert pairs.take('rgb', frame(1.4, picture)) == []              # its pose is on the way
    look, = pairs.take('ar_pose', pose(1.4, facing(50, 0, 0.0)))
    assert look['camera'][0] == 50 and pairs.dropped == 0
    pairs.take('rgb', frame(1.8, picture))
    assert pairs.take('ar_pose', pose(1.9, facing(60, 0, 0.0))) == [] and pairs.dropped == 1


def test_searches_a_few_pictures_a_second(plain):
    pairs, picture, looks = tags.Pairs(TAGS, rate=6), np.zeros((1440, 1920), np.uint8), 0
    for k in range(60):
        pairs.take('ar_pose', pose(k / 30, facing(0, 0, 0)))
        looks += len(pairs.take('rgb', frame(k / 30, picture)))
    assert 10 <= looks <= 13


@pytest.fixture
def video(monkeypatch):
    """Stand in for PyAV: hands every picture out two frames late, as real decoders may."""
    late, made = [], []

    class Codec:

        def decode(self, packet):
            if packet.data == b'broken':
                raise ValueError
            late.append(SimpleNamespace(pts=packet.pts,
                                        to_ndarray=lambda d=packet.data, **_: d))
            return [late.pop(0)] if len(late) > 2 else []

    def create(name, how):
        made.append(Codec())
        return made[-1]
    av = ModuleType('av')
    av.CodecContext = SimpleNamespace(create=create)
    av.Packet = lambda data: SimpleNamespace(data=data, pts=None)
    av.error = SimpleNamespace(InvalidDataError=ValueError)
    monkeypatch.setitem(sys.modules, 'av', av)
    return made


def test_a_late_picture_keeps_its_own_time(video):
    decoder, out = tags.Decoder(), []
    for k in range(8):
        lens = SimpleNamespace(fx=1000 + k)
        data = b'broken' if k == 5 else bytes([k])
        out += decoder.take(SimpleNamespace(keyframe=k == 1, data=data, intrinsics=lens, header=(
            SimpleNamespace(device_time_ns=k * 33_000_000))))
    assert video[0].thread_type == 'SLICE'       # the others wait for later frames
    assert [(t // 33_000_000, picture[0], lens.fx - 1000) for t, picture, lens in out] \
        == [(1, 1, 1), (2, 2, 2), (3, 3, 3), (4, 4, 4)]


def test_watch_never_waits_for_the_reader(plain, monkeypatch):
    picture = draw(1, (0.0, 0.0, 1.0))
    stream = [item for k in range(6) for item in (
        ('ar_pose', pose(k, facing(0, 0, 0))), ('rgb', frame(k, picture)))]
    asked = []
    device = SimpleNamespace(subscribe=asked.append, start=lambda: None,
                             iter=lambda timeout: iter(stream))
    monkeypatch.setitem(sys.modules, 'imuninn', SimpleNamespace(
        connect=lambda address, timeout: asked.append(address) or device))
    monkeypatch.setattr(tags.signal, 'signal', lambda *_: None)

    class Queue(queue.Queue):

        def put(self, item, block=True, timeout=None):
            assert not block, 'this would make the search wait'
            super().put(item, block)

    small, large = Queue(maxsize=2), Queue()
    tags.watch('10.0.0.9', TAGS, small)
    assert asked == ['10.0.0.9', ['ar_pose', 'rgb']] and small.qsize() == 2
    tags.watch('10.0.0.9', TAGS, large)
    items = [large.get() for _ in range(large.qsize())]
    assert len(items) == 7 and items[0]['tags'][0]['tag'] == 1
    assert items[-1] == {'error': 'the phone stopped sending'}


def test_watch_reports_what_went_wrong(monkeypatch):
    monkeypatch.setitem(sys.modules, 'imuninn', None)
    monkeypatch.setattr(tags.signal, 'signal', lambda *_: None)
    out = queue.Queue()
    tags.watch('10.0.0.9', TAGS, out)
    assert 'Error' in out.get()['error']


# --- with a recorded run -----------------------------------------------------

def test_adds_tags_to_a_recorded_run(tmp_path):
    """The robot drives 0.6 m ahead. A tag stands 1 m ahead of its start and 0.2 m to the left."""
    turn, late, shift = 2.0, 0.03, 500.0         # phone world turned; clocks differ
    decisions, poses, looks = [], [], []
    for k in range(120):
        t, x = 10 + k * 0.05, k * 0.005
        decisions.append({'t': t, 'x': x, 'y': 0.0, 'th': 0.0})
        spot, way = x * np.exp(1j * turn) + (7 + 8j), np.exp(1j * turn)
        poses.append({'t': t + late + 0.01 * (k % 3), 'tracking': 3,
                      'device_time_ns': int((t + shift) * 1e9), 'world_tf_device': [
                          [0, 0, -way.real, spot.real], [0, 0, -way.imag, spot.imag]]})
        if k % 4 == 0:
            tag = (1 + 0.2j) * way + (7 + 8j)
            looks.append({'device_time_ns': int((t + shift) * 1e9), 'tracking': 3, 'width': 1920,
                          'focal': 1500.0, 'azimuth': turn, 'elevation': 0.0,
                          'camera': [spot.real, spot.imag, 0.2], 'tags': [
                              {'tag': 1, 'pixels': 150, 'distance_m': 1.0,
                               'world': [tag.real, tag.imag, 0.1]}]})
    (tmp_path / 'meta.json').write_text('{"floor_m": 2.0}')
    for name, rows in (('decisions', decisions), ('phone_pose', poses)):
        (tmp_path / f'{name}.jsonl').write_text('\n'.join(map(json.dumps, rows)))
    (tmp_path / 'tags.jsonl').write_text('found while driving')
    sight, events = tags.add_to_run(looks, TAGS, tmp_path)
    (x, y, _, number), = sight.discs()
    assert number == 1 and (x, y) == (pytest.approx(1, abs=0.02), pytest.approx(0.2, abs=0.02))
    assert [e['type'] for e in events] == ['tag_new'] and 10 < events[0]['t'] < 11
    saved = json.loads((tmp_path / 'seen.json').read_text())
    assert saved['tags'][0]['tag'] == 1 and saved['share_looked_at'] > 0.1
    assert abs(saved['camera_yaw_deg']) < 3 and abs(saved['phone_ahead_m']) < 0.05
    assert len((tmp_path / 'tags_found.jsonl').read_text().splitlines()) == len(looks)
    assert (tmp_path / 'tags.jsonl').read_text() == 'found while driving'
    (tmp_path / 'phone_pose.jsonl').write_text('')
    with pytest.raises(ValueError):
        tags.add_to_run(looks, TAGS, tmp_path)


# --- files and printing ------------------------------------------------------

@pytest.mark.parametrize('content, complaint', [
    ('{}', 'no tags'), ('{"a": {}}', '0 to 586'), ('{"587": {}}', '0 to 586'),
    ('{"1": {"size_m": 10, "radius_m": 0.1}}', 'size_m'), ('{"1": {"size_m": 0.1}}', 'radius_m'),
    ('{', None)])
def test_explains_a_wrong_tags_file(tmp_path, capsys, content, complaint):
    (tmp_path / 'tags.json').write_text(content)
    with pytest.raises(ValueError, match=complaint):
        tags.load_tags(tmp_path / 'tags.json')
    with pytest.raises(SystemExit):
        explorer.parse(['--floor', '2', '--phone', 'x', '--tags', str(tmp_path / 'tags.json')])
    assert '--tags: ' in capsys.readouterr().err


def test_explorer_reads_the_tags_file(tmp_path):
    (tmp_path / 'tags.json').write_text(json.dumps(TAGS))
    args = explorer.parse(['--floor', '2', '--phone', 'x', '--avoid', '--tags',
                           str(tmp_path / 'tags.json')])
    assert args.tags == TAGS and args.avoid is True


def test_printed_page_shows_the_tags(tmp_path):
    """Draw the rectangles of the page as a printer would, and find the tags in the result."""
    import re
    out = subprocess.run([sys.executable, str(ROOT / 'exploration' / 'tags.py'), 'print', '1-2',
                          str(tmp_path / 'tags.html'), '--size', '0.10'],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0 and '2 sheets' in out.stdout
    sheets = (tmp_path / 'tags.html').read_text().split('<section>')[1:]
    assert len(sheets) == 2
    for number, sheet in enumerate(sheets, 1):
        assert 'width="125.0mm"' in sheet and 'must measure 100 mm' in sheet
        paper = np.full((1250, 1250), 255, np.uint8)             # 10 pixels for each mm
        for box in re.findall(r'<rect x="(.*?)" y="(.*?)" width="(.*?)" height="(.*?)"/>', sheet):
            x, y, w, h = (round(10 * float(v)) for v in box)
            paper[y:y + h, x:x + w] = 0
        (found, pixels, _), = find(cv2.copyMakeBorder(paper, 50, 50, 50, 50,
                                                      cv2.BORDER_CONSTANT, value=200))
        assert found == number and pixels == pytest.approx(1000, abs=3)


@pytest.mark.parametrize('text, numbers', [('3', [3]), ('1-3,7', [1, 2, 3, 7])])
def test_reads_a_list_of_numbers(text, numbers):
    assert tags.number_list(text) == numbers


@pytest.mark.parametrize('options', [['x'], ['1-600'], ['1', '--size', '3'], ['3-1']])
def test_refuses_wrong_numbers_and_sizes(tmp_path, options):
    out = subprocess.run([sys.executable, str(ROOT / 'exploration' / 'tags.py'), 'print',
                          options[0], str(tmp_path / 'tags.html'), *options[1:]],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 2 and 'Traceback' not in out.stderr
    assert not (tmp_path / 'tags.html').exists()


def test_summary_says_how_often_and_how_far():
    looks = [{'tags': [{'tag': 1, 'pixels': 100 + k, 'distance_m': 1 + k / 10}]} for k in range(3)]
    assert tags.summary(looks) == ['tag 1: in 3 pictures, 100 to 102 pixels wide, 1.00 to 1.20 m '
                                   'away']
