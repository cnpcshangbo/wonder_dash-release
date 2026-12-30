"""The analysis must give the published numbers, and the right answer where it is known."""
import cmath
import json
import math
from pathlib import Path
import re
import shutil
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))

import analyze_exploration as analysis  # noqa: E402, I100


@pytest.fixture(scope='module')
def run():
    return analysis.Run(ROOT / 'data' / 'frontier-run2')


def test_published_numbers(run):
    """These are the numbers in docs/results-exploration.md."""
    found = analysis.results(run)
    assert found['gain'] == pytest.approx(0.999, abs=0.001)
    assert found['gain_lowest'] == pytest.approx(0.87, abs=0.005)
    assert (found['gain_windows'], found['goals']) == (14, 18)
    assert found['covered_cells'] == run.snapshots[-1]['covered_cells'] == 186
    assert found['path_m'] == pytest.approx(2.18, abs=0.01)
    assert (round(found['turning_s']), round(found['driving_s'])) == (67, 23)
    first, second = found['phone']
    assert (first['angle_deg'], second['angle_deg']) == pytest.approx((184.6, 180.1), abs=0.1)
    assert first['gap_median_m'] == pytest.approx(0.042, abs=0.001)
    assert second['gap_median_m'] == pytest.approx(0.020, abs=0.001)
    assert max(first['gap_most_m'], second['gap_most_m']) < 0.076
    ends = [round(100 * r['end_gap_m'], 1) for r in found['wheels']]
    assert ends == [0.9, 19.0, 6.8, 10.5]


def test_the_angle_is_found_whatever_it_is(run):
    """Turn and move the phone's axes: the angle follows, the distances stay."""
    before = analysis.align(run, 10, 45)
    phone, turned = run.phone, cmath.exp(1j * math.radians(70))
    try:
        run.phone = analysis.Series(phone.times, [v * turned + 3 - 2j for v in phone.values])
        after = analysis.align(run, 10, 45)
        apart = analysis.gaps(run, after, 45, 90)
    finally:
        run.phone = phone
    assert math.degrees(cmath.phase(after[0] / before[0])) == pytest.approx(70, abs=1e-6)
    assert apart == pytest.approx(analysis.gaps(run, before, 45, 90), abs=1e-9)


@pytest.mark.parametrize('direction, gain', [(1, 1.0), (-1, -1.0), (1j, 0.0)])
def test_gain_on_paths_with_a_known_answer(direction, gain):
    """Straight to a goal 100 m away is +1, straight away from it -1, sideways 0."""
    snapshots = [{'t': 0.5 * k, 'goal_x': 100.0, 'goal_y': 0.0, 'phase': 'GO'} for k in range(5)]
    found = analysis.gains(SimpleNamespace(snapshots=snapshots), lambda t: 0.1 * t * direction)
    assert len(found) == 4
    assert found == pytest.approx([gain] * 4, abs=0.01)


def test_the_sample_holds_no_address():
    address = re.compile(r'(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}|\b\d{1,3}(?:\.\d{1,3}){3}\b')
    for file in (ROOT / 'data' / 'frontier-run2').iterdir():
        assert not address.search(file.read_text()), file.name


@pytest.mark.parametrize('seconds', [0.06, 0.6, 15])
def test_short_runs(tmp_path, seconds):
    """The start of the real run: every step from no goal reached to too short for the phone."""
    folder = cut(tmp_path / 'short', seconds)
    found = analysis.results(analysis.Run(folder))
    assert found['goals'] >= 1 and found['phone'] == [] and found['covered_cells'] >= 25
    analysis.report(found)
    analysis.draw(analysis.Run(folder), tmp_path / 'map.svg')


def test_says_so_when_nothing_was_explored(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['analyze', str(cut(tmp_path / 'none', -0.001))])
    with pytest.raises(SystemExit, match='too short'):
        analysis.main()


def cut(folder, seconds):
    """Copy the sample as if the run had ended after so many seconds."""
    shutil.copytree(ROOT / 'data' / 'frontier-run2', folder)
    for file in folder.glob('*.csv'):
        head, *rows = file.read_text().splitlines()
        rows = [row for row in rows if float(row.split(',')[0]) <= seconds]
        file.write_text('\n'.join([head, *rows]) + '\n')
    about = json.loads((folder / 'run.json').read_text())
    (folder / 'run.json').write_text(json.dumps(dict(about, explored_s=max(seconds, 0))))
    return folder
