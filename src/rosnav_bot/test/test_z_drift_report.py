import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import z_drift_report as zd  # noqa: E402


def test_no_drift_with_offset_removed():
    t = np.linspace(0, 10, 11)
    r = zd.z_drift(t, 0.1 * t + 5.0, t, 0.1 * t)
    assert r['max_abs'] < 1e-9 and r['n'] == 11


def test_flat_truth_with_drifting_estimate():
    t = np.linspace(0, 10, 11)
    r = zd.z_drift(t, np.zeros(11), t, 0.08 * t)
    assert r['max_abs'] == pytest.approx(0.8) and r['end'] == pytest.approx(0.8)


def test_interpolates_and_drops_outside_span():
    r = zd.z_drift([0, 10], [0, 1], [-5, 5, 20], [9, 0.5, 9])
    assert r['n'] == 1 and r['max_abs'] == 0.0


def test_relative_aligns_clocks():
    r = zd.z_drift([100, 110], [0, 1], [5, 15], [0, 1], relative=True)
    assert r['max_abs'] < 1e-9
    with pytest.raises(ValueError):
        zd.z_drift([100, 110], [0, 1], [5, 15], [0, 1])


def test_cli_exit_code(tmp_path):
    (tmp_path / 't.csv').write_text('x,y,z,t\n0,0,0,0\n0,0,0,10\n')
    (tmp_path / 'e.csv').write_text('t,z\n0,0\n10,0.9\n')
    assert zd.main([str(tmp_path / 't.csv'), str(tmp_path / 'e.csv')]) == 1
    assert zd.main([str(tmp_path / 't.csv'), str(tmp_path / 'e.csv'), '--max-drift', '2']) == 0


def test_missing_column(tmp_path):
    (tmp_path / 'b.csv').write_text('x,y\n1,2\n')
    with pytest.raises(ValueError):
        zd.load_cols(str(tmp_path / 'b.csv'), ['t', 'z'])


def test_sim_time_column_matches_slow_sim(tmp_path):
    # sim at half real time: truth climbs 0 -> 1 m over 20 wall s = 10 sim s; the estimate is exact, stamped in sim time
    (tmp_path / 't.csv').write_text('z,t,sim_t\n0,0,\n' + ''.join(f'{i / 20},{i},{100 + i / 2}\n' for i in range(21)))
    (tmp_path / 'e.csv').write_text('t,z\n' + ''.join(f'{100 + i},{i / 10}\n' for i in range(11)))
    args = [str(tmp_path / 't.csv'), str(tmp_path / 'e.csv')]
    assert zd.main(args + ['--sim-time']) == 0


def test_sim_time_needs_the_column(tmp_path):
    (tmp_path / 't.csv').write_text('z,t\n0,0\n0,1\n')
    (tmp_path / 'e.csv').write_text('t,z\n0,0\n')
    with pytest.raises(ValueError, match='sim_t'):
        zd.main([str(tmp_path / 't.csv'), str(tmp_path / 'e.csv'), '--sim-time'])
