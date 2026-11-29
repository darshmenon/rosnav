"""Narrow-corridor study: scenario generator, wall handling and the pre-written verdict rule."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import ttc_corridor as cc  # noqa: E402


def test_scenario_is_repeatable_and_varied():
    assert cc.make_corridor(3) == cc.make_corridor(3)
    assert len({cc.make_corridor(s)[0][1] for s in range(8)}) > 4


@pytest.mark.parametrize('seed', range(20))
def test_loiterers_leave_a_gap_to_squeeze_through(seed):
    a, b = cc.make_corridor(seed)[:2]
    assert a[2:] == (0.0, 0.0) and b[2:] == (0.0, 0.0) and a[1] * b[1] < 0
    assert 0.2 <= abs(a[1]) <= 0.35 and 0.2 <= abs(b[1]) <= 0.35


def test_trial_records_stall_and_is_repeatable():
    r = cc.run_trial('stop', 'stop', 1.0, 0, timeout=25)
    assert r == cc.run_trial('stop', 'stop', 1.0, 0, timeout=25)
    assert set(r) >= {'success', 'reached', 'contacts', 'wall', 'time_s'}


def _rows(label, ok, t=40.0):
    return [dict(label=label, success=i < ok, reached=i < ok, contacts=0, wall=0, time_s=t) for i in range(20)]


def _all(**ok):
    labels = {'none': 0, 'stop': 0, 'vo': 0, 'shadow x1': 0, 'ttc x1': 0, 'ttc x2': 0}
    labels.update({k.replace('_', ' '): v for k, v in ok.items()})
    return [r for l, n in labels.items() for r in _rows(l, n)]


def test_verdict_rule():
    ref, a = cc.verdict(_all(stop=5, vo=8, ttc_x1=11, ttc_x2=10))
    assert ref == 'vo' and a['ttc x1']['verdict'] == 'pass' and a['ttc x2']['verdict'].startswith('does not')
    assert cc.verdict(_all(vo=18, ttc_x1=20))[1]['ttc x1']['verdict'].startswith('uninformative')
    rows = _all(stop=5, vo=8, ttc_x1=12)
    for r in rows:
        if r['label'] == 'ttc x1':
            r['time_s'] = 70.0
    assert cc.verdict(rows)[1]['ttc x1']['verdict'].startswith('does not')
