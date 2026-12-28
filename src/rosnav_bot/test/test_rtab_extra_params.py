import importlib.util
import os

import pytest


def _common():
    sp = importlib.util.spec_from_file_location(
        'c_rtab', os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py'))
    c = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(c)
    return c


c = _common()


def test_empty():
    assert c.parse_rtab_extra_params('') == {}
    assert c.parse_rtab_extra_params('   ') == {}
    assert c.parse_rtab_extra_params(None) == {}


def test_one_and_many_ordered():
    assert c.parse_rtab_extra_params('Vis/MinInliers=30') == {'Vis/MinInliers': '30'}
    d = c.parse_rtab_extra_params('Vis/MinInliers=30;Rtabmap/LoopThr=0.15;A/B=x')
    assert list(d.items()) == [('Vis/MinInliers', '30'), ('Rtabmap/LoopThr', '0.15'), ('A/B', 'x')]


def test_spaces_and_trailing_semicolon():
    assert c.parse_rtab_extra_params(' A/B = 1 ; C/D=2 ;') == {'A/B': '1', 'C/D': '2'}


@pytest.mark.parametrize('bad', ['novalue', 'A=', '=1', 'A=1;oops'])
def test_malformed(bad):
    with pytest.raises(ValueError, match='malformed'):
        c.parse_rtab_extra_params(bad)


def test_duplicate_last_wins():
    assert c.parse_rtab_extra_params('A=1;B=2;A=3') == {'B': '2', 'A': '3'}


def test_overrides_win_over_defaults():
    params = {'Reg/Strategy': '2', 'Vis/MinInliers': '20'}
    applied = c.apply_rtab_extra_params(params, 'Vis/MinInliers=30;New/Key=1')
    assert params == {'Reg/Strategy': '2', 'Vis/MinInliers': '30', 'New/Key': '1'}
    assert applied == {'Vis/MinInliers': '30', 'New/Key': '1'}


def test_unset_changes_nothing():
    params = {'Reg/Strategy': '2'}
    assert c.apply_rtab_extra_params(params, '') == {}
    assert c.apply_rtab_extra_params(params, None) == {}
    assert params == {'Reg/Strategy': '2'}


def test_wired_into_node_after_defaults():
    src = open(os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py')).read()
    body = src[src.index('def rtabmap_vslam_node'):]
    assert body.index("params['database_path']") < body.index("apply_rtab_extra_params(params, os.environ.get('RTAB_EXTRA_PARAMS'")
