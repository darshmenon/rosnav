#!/usr/bin/env python3
"""Tests for scripts/exploration_log.py and its frontier_explorer hook."""
import importlib.util
import json
import os

import pytest

_HERE = os.path.dirname(__file__)
_spec = importlib.util.spec_from_file_location(
    'exploration_log', os.path.join(_HERE, '..', 'scripts', 'exploration_log.py'))
xl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(xl)

import test_frontier_explorer as tfe  # noqa: E402


def _cand(i, gain, dist, score, **kw):
    return dict(id=f'F{i}', point=(float(i), 0.0), gain=gain, distance=dist, score=score, **kw)


@pytest.mark.parametrize('reason,phrase', [
    ('failed_recently', 'failed-radius'), ('blacklisted', 'blacklisted'),
    ('suspicious', 'suspicious'), ('visited', 'already visited'),
    ('below_min_goal_info_gain', 'min_goal_info_gain'),
    ('suppressed_area', 'suppressed')])
def test_each_reject_reason_explained(reason, phrase):
    log = xl.ExplorationLog(clock=lambda: 1.0)
    log.record_reject('F1', reason, (1.0, 0.0))
    log.record_pick(1, 'F3', [_cand(3, 14.2, 2.1, 9.0)])
    text = log.explain(1)
    assert text.startswith('chose F3 (gain 14.2 m2, 2.1 m) over F1 because F1 ')
    assert phrase in text
    assert log.summarize()['rejects'] == {reason: 1}


def test_explain_exact_sentence_and_lower_scored():
    log = xl.ExplorationLog()
    log.record_reject('F1', 'failed_recently')
    log.record_pick(7, 'F3', [_cand(3, 14.2, 2.1, 9.3), _cand(2, 3.0, 1.0, 4.1)])
    assert log.explain(7) == ('chose F3 (gain 14.2 m2, 2.1 m) over F1, F2 because '
                              'F1 was inside a failed-radius; F2 scored lower (4.1 vs 9.3)')
    assert 'no pick' in log.explain(99)


def test_explain_switch_margin_and_hysteresis_and_outcome():
    log = xl.ExplorationLog()
    log.record_pick(1, 'F2', [_cand(2, 5.0, 1.0, 8.0, hysteresis_bonus=1.5), _cand(4, 6, 1, 8.5)],
                    switch={'decision': 'kept_incumbent', 'margin': 0.15, 'incumbent': 'F2'})
    log.record_event('cancel', 1, 'nav_stall')
    s = log.explain(1)
    assert 'keeping the current goal' in s and '0.15 switch margin' in s
    assert '+1.5 hysteresis bonus' in s and s.endswith('then cancel (nav_stall)')


def test_jsonl_round_trip_and_summary(tmp_path):
    path = str(tmp_path / 'x.jsonl')
    log = xl.ExplorationLog(path)
    log.record_reject('F1', 'visited')
    log.record_pick(1, 'F2', [_cand(2, 1.0, 1.0, 2.0)])
    log.record_event('finish', None, 'plateau')
    rt = xl.ExplorationLog.from_jsonl(open(path).read())
    assert rt.records == log.records and log.to_jsonl() == open(path).read()
    assert all(json.loads(l) for l in log.to_jsonl().splitlines())
    sm = rt.summarize()
    assert sm['picks'] == 1 and sm['finish_reason'] == 'plateau'
    assert rt.explain(1) == log.explain(1)


def test_cli_prints_timeline(tmp_path, capsys):
    path = str(tmp_path / 'x.jsonl')
    log = xl.ExplorationLog(path)
    log.record_pick(1, 'F2', [_cand(2, 1.0, 1.0, 2.0)])
    log.record_event('finish', None, 'no_frontiers')
    assert xl.main([path]) == 0
    out = capsys.readouterr().out
    assert 'goal 1: chose F2' in out and 'finish: no_frontiers' in out and 'summary:' in out
    assert xl.main([]) == 2


def test_off_by_default():
    ex = tfe._pick_explorer(0.0, None)
    assert getattr(ex, '_xlog', None) is None
    assert ex._best_frontier([tfe._fr(5.0, 1.0)], (0.0, 0.0))[0] == (5.0, 0.0)
    assert 'exploration_log_path' in open(os.path.join(
        _HERE, '..', 'scripts', 'frontier_explorer.py')).read()


def test_explorer_hook_logs_rejects_and_pick(tmp_path):
    ex = tfe._pick_explorer(0.15, (5.0, 0.0))
    ex._xlog = xl.ExplorationLog(str(tmp_path / 'e.jsonl'))
    ex._recently_failed = lambda x, y: x == 1.0
    ex._already_visited = lambda x, y: x == 2.0
    ex._near_stuck = lambda x, y: x == 3.0
    ex._min_info_gain = 0.5
    ex._costmap_allows = lambda x, y: x != 4.0
    ex._iteration = 0
    frs = [tfe._fr(float(i), 1.0) for i in (1, 2, 3, 4)]
    for f in frs:
        f['info_gain'] = 1.0
    low = tfe._fr(7.0, 9.0)           # below min gain
    good = tfe._fr(8.0, 5.0)
    good['info_gain'] = 2.0
    for f in frs:
        f['info_gain'] = 1.0
    goal, _ = ex._best_frontier(frs + [low, good], (0.0, 0.0))
    assert goal == (8.0, 0.0)
    pick = ex._xlog.records[-1]
    reasons = {r['id']: r['reason'] for r in pick['rejects']}
    assert reasons == {'F1': 'failed_recently', 'F2': 'visited', 'F4': 'costmap',
                       'F3': 'suppressed_area', 'F5': 'below_min_goal_info_gain'}
    assert pick['chosen'] == 'F6' and pick['goal_id'] == 1
    assert 'chose F6' in ex._xlog.explain(1)
    ev = ex._xlog.records
    assert open(str(tmp_path / 'e.jsonl')).read().count('\n') == len(ev)


def test_explorer_hook_blacklisted_vs_visited():
    ex = tfe._pick_explorer(0.0, None)
    ex._xlog = xl.ExplorationLog()
    ex._revisit_r = 0.3
    ex._blacklisted_visited = [(1.0, 0.0)]
    ex._already_visited = lambda x, y: x in (1.0, 2.0)
    ex._best_frontier([tfe._fr(1.0, 1.0), tfe._fr(2.0, 1.0), tfe._fr(5.0, 1.0)], (0.0, 0.0))
    r = {x['id']: x['reason'] for x in ex._xlog.records[-1]['rejects']}
    assert r == {'F1': 'blacklisted', 'F2': 'visited'}


# ----------------------------------------------------------------------
# HTML report + verdict
# ----------------------------------------------------------------------
def _log_with(finish, rejects=(), cancels=()):
    log = xl.ExplorationLog(clock=lambda: 1.0)
    for i, (fid, reason, note) in enumerate(rejects):
        log.record_reject(fid, reason, (1.0, 0.0), note)
    log.record_pick(1, 'F3', [_cand(3, 14.2, 2.1, 9.0), _cand(4, 5.0, 3.0, 4.0)])
    for c in cancels:
        log.record_event('cancel', 1, c)
    if finish:
        log.record_event('finish', 1, finish)
    return log


def test_html_contains_picks_rejects_events_and_is_self_contained():
    log = _log_with('plateau', rejects=[('F1', 'visited', ''), ('F2', 'suspicious', 'wide')],
                    cancels=['nav_stall'])
    page = log.to_html()
    assert page.startswith('<!doctype html>') and page.rstrip().endswith('</html>')
    assert 'F3' in page and 'F4' in page and log.explain(1).split(' (')[0] in page
    assert 'visited' in page and 'suspicious' in page and 'nav_stall' in page and 'plateau' in page
    assert '<script' not in page and 'http' not in page


def test_html_escapes_script_in_reject_note():
    log = _log_with('plateau', rejects=[('F1', 'visited', '<script>alert(1)</script>')])
    page = log.to_html()
    assert '<script>' not in page and '&lt;script&gt;' in page


def test_html_empty_log_is_valid_page(tmp_path):
    log = xl.ExplorationLog()
    page = log.to_html()
    assert page.startswith('<!doctype html>') and '</html>' in page
    assert 'empty' in page
    out = tmp_path / 'r.html'
    log.write_html(str(out))
    assert out.read_text().startswith('<!doctype html>')


@pytest.mark.parametrize('finish,cancels,rejects,needles', [
    ('no_frontiers', [], [], ['no frontiers were left']),
    ('plateau', [], [], ['plateau']),
    ('all_suppressed', ['nav_stall', 'goal_timeout'],
     [('F1', 'failed_recently', ''), ('F2', 'blacklisted', '')],
     ['suppressed', '2 rejected', 'failed_frontier_min_radius', '1 goal_timeout', '1 nav_stall']),
    ('robot_fallen', ['fall'], [], ['fallen', '1 goal(s) cancelled by the fall', 'check the walker']),
    ('weird_reason', [], [], ['weird_reason'])])
def test_verdict_per_finish_reason(finish, cancels, rejects, needles):
    v = _log_with(finish, rejects, cancels).verdict()
    for n in needles:
        assert n in v


def test_verdict_no_finish_and_empty():
    assert 'No finish was recorded' in _log_with(None).verdict()
    assert 'empty' in xl.ExplorationLog().verdict()


def test_cli_html_writes_file(tmp_path):
    src = tmp_path / 'a.jsonl'
    src.write_text(_log_with('plateau').to_jsonl())
    out = tmp_path / 'o.html'
    assert xl.main([str(src), '--html', str(out)]) == 0
    assert 'plateau' in out.read_text()
