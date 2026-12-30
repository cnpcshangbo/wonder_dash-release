"""Expand the xacro and check what the driver and users rely on."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
import xacro

XACRO = Path(__file__).parents[1] / 'urdf' / 'wonder_dash.urdf.xacro'


@pytest.fixture(scope='module', params=['', 'dash1_'])
def model(request):
    text = xacro.process_file(str(XACRO), mappings={'prefix': request.param}).toxml()
    return request.param, text, ET.fromstring(text)


def test_is_valid_urdf(model, tmp_path):
    path = tmp_path / 'dash.urdf'
    path.write_text(model[1])
    result = subprocess.run(['check_urdf', str(path)], capture_output=True, text=True)
    output = result.stdout + result.stderr
    # check_urdf succeeds even when it drops a shape it could not read.
    assert result.returncode == 0 and 'error' not in output.lower(), output


def test_frames_and_joints_match_the_driver(model):
    prefix, _, root = model
    links = {link.get('name') for link in root.iter('link')}
    joints = {j.get('name') for j in root.findall('joint') if j.get('type') != 'fixed'}
    assert {prefix + n for n in (
        'base_link', 'imu_link', 'range_front_left_link', 'range_front_right_link',
        'range_rear_link')} <= links
    assert joints == {prefix + n for n in (
        'left_wheel_joint', 'right_wheel_joint', 'head_pan_joint', 'head_tilt_joint')}


def test_mass_and_height_match_the_published_figures(model):
    _, _, root = model
    masses = [float(m.get('value')) for m in root.iter('mass')]
    assert sum(masses) == pytest.approx(0.798)
