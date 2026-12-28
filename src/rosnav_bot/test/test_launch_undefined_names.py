"""Launch files only fail at launch time; catch NameError-class bugs statically."""
import glob
import os
import subprocess
import sys

import pytest

pytest.importorskip('pyflakes')
LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch')


@pytest.mark.parametrize('path', sorted(glob.glob(os.path.join(LAUNCH, '*.py'))), ids=os.path.basename)
def test_no_undefined_names(path):
    out = subprocess.run([sys.executable, '-m', 'pyflakes', path], capture_output=True, text=True).stdout
    bad = [l for l in out.splitlines() if 'undefined name' in l]
    assert not bad, '\n'.join(bad)


def test_openvins_branch_present_and_names_defined():
    text = open(os.path.join(LAUNCH, 'slam_nav.launch.py')).read()
    assert 'use_openvins' in text and "'openvins'" in text
    out = subprocess.run([sys.executable, '-m', 'pyflakes', os.path.join(LAUNCH, 'slam_nav.launch.py')],
                         capture_output=True, text=True).stdout
    assert 'use_openvins' not in out


def test_visual_health_block_names_defined():
    path = os.path.join(LAUNCH, 'slam_nav.launch.py')
    assert 'visual_health_map.py' in open(path).read()
    out = subprocess.run([sys.executable, '-m', 'pyflakes', path], capture_output=True, text=True).stdout
    assert 'visual_health' not in out
