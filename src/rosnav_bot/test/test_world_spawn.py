"""world_spawn lookup and the nav matrix script's use of it (no ROS graph, no Gazebo)."""
import glob
import importlib.util
import math
import os
import re
import subprocess
import sys

import pytest

PKG = os.path.join(os.path.dirname(__file__), '..')
_spec = importlib.util.spec_from_file_location('world_spawn', os.path.join(PKG, 'scripts', 'world_spawn.py'))
ws = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ws)
WORLDS = sorted(os.path.basename(p)[:-6] for p in glob.glob(os.path.join(PKG, 'worlds', '*.world')))


@pytest.mark.parametrize('world', WORLDS)
def test_every_world_resolves_to_a_spawn(world):
    x, y, yaw, src = ws.spawn_for(world)
    assert all(math.isfinite(v) for v in (x, y, yaw)) and src in ('table', 'generic')


def test_a_world_without_a_world_file_has_no_spawn():
    with pytest.raises(ValueError):
        ws.spawn_for('no_such_world')
    r = subprocess.run([sys.executable, os.path.join(PKG, 'scripts', 'world_spawn.py'), 'no_such_world'],
                       capture_output=True, text=True)
    assert r.returncode == 3 and r.stdout == ''


def test_table_entries_name_existing_worlds():
    mod = ws._launch_module()
    stale = sorted(w for w in mod._WORLD_SPAWN_DEFAULTS if w not in WORLDS)
    assert not stale, f'spawn table has entries for worlds with no .world file: {stale}'


def test_cli_prints_three_numbers():
    out = subprocess.check_output([sys.executable, os.path.join(PKG, 'scripts', 'world_spawn.py'), 'cafe'],
                                  text=True).split()
    assert [float(v) for v in out] == [0.0, -2.0, -1.57]


def test_benchmark_defaults_are_the_cafe_spawn_and_hospital_differs():
    src = open(os.path.join(PKG, 'scripts', 'benchmark.py')).read()
    d = {k: float(re.search(rf"declare_parameter\('{k}', (-?[\d.]+)\)", src).group(1))
         for k in ('spawn_x', 'spawn_y', 'spawn_yaw')}
    cafe = ws.spawn_for('cafe')[:3]
    assert (d['spawn_x'], d['spawn_y'], d['spawn_yaw']) == cafe
    hx, hy, _, src_h = ws.spawn_for('hospital')
    # the old matrix runs: hospital was driven with the cafe defaults, 3.354 m apart
    assert round(math.hypot(hx - d['spawn_x'], hy - d['spawn_y']), 3) == 3.354


def test_matrix_script_passes_the_looked_up_spawn():
    text = open(os.path.join(PKG, 'scripts', 'benchmark_nav_matrix.sh')).read()
    assert 'world_spawn.py' in text
    for p in ('spawn_x:=$SPAWN_X', 'spawn_y:=$SPAWN_Y', 'spawn_yaw:=$SPAWN_YAW',
              'spawn_check_m:=', 'instant_success_s:='):
        assert p in text, p


def test_every_script_that_runs_benchmark_nav_mode_passes_the_spawn_and_the_guards():
    scripts = [p for p in glob.glob(os.path.join(PKG, 'scripts', '*.sh'))
               if 'benchmark.py' in open(p).read() and 'mode:=nav' in open(p).read()]
    assert scripts, 'expected benchmark_nav_matrix.sh at least'
    for p in scripts:
        text = open(p).read()
        for needle in ('spawn_x:=', 'spawn_y:=', 'spawn_yaw:=', 'spawn_check_m:=', 'instant_success_s:='):
            assert needle in text, f'{os.path.basename(p)} runs benchmark.py mode:=nav without {needle}'
