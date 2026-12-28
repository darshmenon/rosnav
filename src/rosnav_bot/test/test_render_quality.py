"""render_quality:=high is visual-only: collision, inertia, joints, poses, physics, plugins and the benchmark scenario are byte-identical
with the flag on and off. Static: no Gazebo is started (uses xacro and `gz sdf -p`, offline converters)."""
import hashlib
import importlib.util
import inspect
import json
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

import pytest

PKG = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, os.path.join(PKG, 'launch'))
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import _common  # noqa: E402

pytestmark = pytest.mark.skipif(shutil.which('gz') is None or shutil.which('xacro') is None, reason='needs xacro and gz sdf')
MOVER_OFF_SHA256 = 'af88b6789a62117c8481ada9711f7ce5cc2844285cf5197e4bea2db77d80e56b'     # MOVER_SDF before this feature existed
VISUAL_ONLY = ('visual', 'light', 'scene')


def strip_visuals(root):
    """Copy of the tree without <visual>, <light> and <scene> elements (the only things the flag may change)."""
    root = ET.fromstring(ET.tostring(root))
    for parent in root.iter():
        for child in list(parent):
            if child.tag in VISUAL_ONLY:
                parent.remove(child)
    return root


def canon(root):
    """Serialisation with indentation whitespace dropped (the writer re-indents when elements are added or removed)."""
    root = ET.fromstring(ET.tostring(root))
    for e in root.iter():
        e.text = (e.text or '').strip() or None
        e.tail = None
    return ET.tostring(root, encoding='unicode')


def baked(tmp_path, world, mode):
    pkg_share = PKG
    out = _common.baked_robot_world(
        os.path.join(PKG, 'worlds', f'{world}.world'), pkg_share, 'rosnav_bot', 0.0, -2.0, 0.3, -1.57,
        urdf_path=os.path.join(PKG, 'urdf', 'robot.urdf.xacro'), render_quality=mode)
    return ET.parse(out).getroot()


@pytest.mark.parametrize('world', ['empty_room', 'cafe'])
def test_baked_world_is_identical_apart_from_visuals_lights_and_scene(world, tmp_path):
    off, high = baked(tmp_path, world, 'off'), baked(tmp_path, world, 'high')
    assert canon(strip_visuals(off)) == canon(strip_visuals(high))
    for tag in ('collision', 'inertial', 'joint', 'physics', 'plugin'):                       # explicit, in case strip changes
        a = [canon(e) for e in off.iter(tag)]
        b = [canon(e) for e in high.iter(tag)]
        assert a == b and (a or tag in ('joint',)), tag


def test_high_adds_visual_things_and_off_adds_nothing(tmp_path):
    off, high = baked(tmp_path, 'empty_room', 'off'), baked(tmp_path, 'empty_room', 'high')
    w_off, w_high = off.find('world') if off.tag != 'world' else off, high.find('world') if high.tag != 'world' else high
    assert w_off.find('scene') is None and w_off.find("light[@name='render_fill']") is None
    assert w_high.find('scene') is not None and w_high.find("light[@name='render_fill']") is not None
    assert len(list(high.iter('pbr'))) > 0 and len(list(off.iter('pbr'))) == 0


def test_off_is_the_default_and_a_noop():
    w = ET.fromstring('<world><light name="s" type="directional"/><model name="m"><link name="l"><visual name="v"><material>'
                      '<diffuse>1 0 0 1</diffuse></material></visual></link></model></world>')
    before = canon(w)
    _common.apply_render_quality(w)
    _common.apply_render_quality(w, 'off')
    assert canon(w) == before
    with pytest.raises(ValueError):
        _common.apply_render_quality(w, 'ultra')
    assert 'render_quality: str = \'off\'' in inspect.getsource(_common.baked_robot_world)


def test_pbr_only_on_coloured_visuals_and_existing_scene_is_kept():
    w = ET.fromstring('<world><scene><ambient>0 0 0 1</ambient></scene><model name="m"><link name="l">'
                      '<visual name="a"><material><diffuse>1 0 0 1</diffuse></material></visual>'
                      '<visual name="b"><geometry/></visual></link></model></world>')
    _common.apply_render_quality(w, 'high')
    assert len(list(w.iter('pbr'))) == 1 and w.find('scene/ambient').text == '0 0 0 1' and w.find('scene/shadows') is None


def _crossing_scenario():
    spec = importlib.util.spec_from_file_location('crossing_scenario_rq', os.path.join(PKG, 'scripts', 'crossing_scenario.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_mover_off_is_the_original_bytes_and_high_changes_only_the_visual():
    cs = _crossing_scenario()
    assert hashlib.sha256(cs.MOVER_SDF.encode()).hexdigest() == MOVER_OFF_SHA256 == hashlib.sha256(cs.mover_sdf('off').encode()).hexdigest()
    off, high = ET.fromstring(cs.mover_sdf('off').split('?>', 1)[1]), ET.fromstring(cs.mover_sdf('high').split('?>', 1)[1])
    assert canon(strip_visuals(off)) == canon(strip_visuals(high))
    mesh = high.find('.//visual/geometry/mesh/uri').text
    if mesh.startswith('file://model://'):
        pytest.skip('models/person_standing is gitignored and absent in a fresh clone')
    assert mesh.startswith('file://') and os.path.isfile(mesh[len('file://'):])
    assert off.find('.//collision/geometry/cylinder/radius').text == high.find('.//collision/geometry/cylinder/radius').text
    with pytest.raises(ValueError):
        cs.mover_sdf('ultra')


def test_benchmark_scenario_does_not_depend_on_the_flag():
    import crossing_core as cc
    assert 'render' not in ' '.join(inspect.signature(cc.make_trial).parameters)
    import export_scenarios as ex
    copy = os.path.expanduser('~/isaac-navigation/scenarios/crossing_head_on_v1.json')
    if os.path.isfile(copy):
        assert json.load(open(copy)) == ex.build(30)                                          # same trials as before the feature
    assert cc.make_trial('head_on', 5) == cc.make_trial('head_on', 5)


def test_launch_default_off_and_script_passes_it_only_when_asked():
    launch = open(os.path.join(PKG, 'launch', 'slam_nav.launch.py')).read()
    assert re.search(r"name='render_quality', default_value='off'", launch)
    script = open(os.path.join(PKG, 'scripts', 'benchmark_crossing.sh')).read()
    assert script.count('${RENDER_QUALITY:-off}" = high') == 2 and 'render_quality:=high' in script
