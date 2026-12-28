import importlib.util
import os

import pytest

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'walker_speed_cap.py')
_s = importlib.util.spec_from_file_location('walker_speed_cap', _p)
w = importlib.util.module_from_spec(_s)
_s.loader.exec_module(w)

HDR = 'controller,trial,reached,fell,mean_speed,cmd\n'


def csv_of(rows):
    return HDR + ''.join('rl,1,%d,%d,%s,%s\n' % r for r in rows)


LADDER = csv_of([
    (0, 0, 0.02, 0.1), (0, 0, 0.04, 0.1), (0, 0, 0.02, 0.1),
    (1, 0, 0.41, 0.2), (1, 0, 0.33, 0.2), (1, 0, 0.42, 0.2),
    (1, 0, 0.5, 0.3), (1, 0, 0.43, 0.3), (0, 1, 0.43, 0.3),
])


def test_recommends_lowest_clean_above_stall():
    r = w.analyse(LADDER)
    assert r['recommended_command'] == 0.2
    c = {x['command']: x for x in r['cells']}
    assert c[0.1]['stalled'] and c[0.1]['reached'] == 0
    assert c[0.3]['falls'] == 1


def test_stall_exclusion_even_if_clean():
    # stalled cmd 0.1 "reached" everything with no falls but crawled
    t = csv_of([(1, 0, 0.02, 0.1)] * 3 + [(1, 0, 0.4, 0.2)] * 3)
    assert w.analyse(t)['recommended_command'] == 0.2


def test_no_recommendation_below_stalled_command():
    # 0.2 is clean but 0.3 stalled -> nothing at or below 0.3 allowed
    t = csv_of([(1, 0, 0.4, 0.2)] * 3 + [(0, 0, 0.01, 0.3)] * 3)
    r = w.analyse(t)
    assert r['recommended_command'] is None


def test_fall_exclusion():
    t = csv_of([(1, 0, 0.4, 0.2), (1, 1, 0.4, 0.2), (1, 0, 0.4, 0.2),
                (1, 0, 0.5, 0.3)] + [(1, 0, 0.5, 0.3)] * 2)
    assert w.analyse(t)['recommended_command'] == 0.3


def test_warnings():
    r = w.analyse(LADDER)
    assert 'provisional' in r['warnings']
    assert 'n=3 per cell is too thin to call safe' in r['warnings']
    assert any(x.startswith('command is not actual speed (actual about 0.39')
               for x in r['warnings'])


def test_n_ge_10_drops_thin_warning():
    t = csv_of([(1, 0, 0.4, 0.2)] * 10)
    r = w.analyse(t)
    assert not any('too thin' in x for x in r['warnings'])


def test_snippet_commented_provisional():
    s = w.nav2_snippet(w.analyse(LADDER))
    assert s.startswith('# PROVISIONAL')
    assert 'max_vel_x: 0.2' in s


@pytest.mark.parametrize('bad', ['', '   \n', 'a,b\n1,2\n', HDR, HDR + 'rl,1,x,y,z,q\n'])
def test_bad_input_raises(bad):
    with pytest.raises(ValueError):
        w.analyse(bad)


def test_cli_missing_file(tmp_path):
    assert w.main([str(tmp_path / 'nope.csv')]) == 1
