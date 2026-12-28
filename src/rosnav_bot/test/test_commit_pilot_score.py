"""eval/score_commit_pilot.py on fake run folders (no ROS, no sim)."""
import importlib.util
import json
import os

_S = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'eval', 'score_commit_pilot.py')
_spec = importlib.util.spec_from_file_location('score_commit_pilot', _S)
sp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sp)
SEEDS = list(range(60, 68))


def trial(out, arm, seed, clean=True, valid=True, contacts=None, frozen=1.0, commit=True):
    contacts = (0 if clean else 2) if contacts is None else contacts
    row = {'kind': 'head_on', 'arm': arm, 'seed': seed, 'valid': valid, 'reached': clean, 'contacts': contacts,
           'frozen_s': frozen}
    json.dump(row, open(f'{out}/{arm}_head_on_s{seed}.json', 'w'))
    if arm == 'cvc':
        line = ("[INFO] [1798.2] [dynamic_obstacle_predictor]: [commit_side] committed sides {7: -1.0} "
                "info={7: {'side': -1.0, 't': 41.5, 'dist_m': 1.9}}\n") if commit else 'nothing here\n'
        open(f'{out}/{arm}_head_on_s{seed}.launch.log', 'w').write('boot\n' + line)


def folder(tmp_path, cv_contacts, cvc_clean, cvc_contacts_when_not_clean=2):
    for i, s in enumerate(SEEDS):
        trial(tmp_path, 'cv', s, clean=False, contacts=1 if i < cv_contacts else 0)
        trial(tmp_path, 'cvc', s, clean=i < cvc_clean, contacts=0 if i < cvc_clean else cvc_contacts_when_not_clean)
    return str(tmp_path)


def test_pass_records_commit_distance(tmp_path):
    r = sp.score(folder(tmp_path, cv_contacts=8, cvc_clean=7), SEEDS)
    assert r['verdict'] == 'PASS' and r['arms']['cvc']['clean'] == 7
    assert r['cvc_commits'][60] == {'side': -1.0, 't': 41.5, 'dist_m': 1.9}
    assert sp.main([str(tmp_path)]) == 0


def test_fewer_than_six_clean_fails(tmp_path):
    assert sp.score(folder(tmp_path, cv_contacts=8, cvc_clean=5), SEEDS)['verdict'] == 'FAIL'


def test_contact_regression_fails_even_with_six_clean(tmp_path):
    # cv had 1 trial with contact, cvc has 2: six clean is not enough
    r = sp.score(folder(tmp_path, cv_contacts=1, cvc_clean=6), SEEDS)
    assert r['conditions'] == {'cvc_clean_at_least_6_of_8': True, 'no_contact_regression': False}
    assert r['verdict'] == 'FAIL'


def test_missing_trial_is_incomplete_not_judged(tmp_path):
    out = folder(tmp_path, 8, 8)
    os.remove(f'{out}/cvc_head_on_s63.json')
    assert sp.score(out, SEEDS)['verdict'] == 'INCOMPLETE' and sp.main([out]) == 2


def test_invalid_trial_is_not_clean(tmp_path):
    out = folder(tmp_path, 8, 7)
    trial(out, 'cvc', 60, clean=True, valid=False)
    assert sp.score(out, SEEDS)['arms']['cvc']['clean'] == 6


def test_trials_without_a_commit_line_are_reported(tmp_path):
    out = folder(tmp_path, 8, 7)
    trial(out, 'cvc', 61, clean=True, commit=False)
    assert sp.score(out, SEEDS)['cvc_trials_without_commit'] == 1


def test_log_format_matches_what_the_node_prints():
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    import commit_side as cs
    c = cs.CommitSide()
    for k in range(8):
        c.update(k * 0.3, (0.0, 0.0, 0.0), [{'id': 7, 'x': 1.8, 'y': 0.15, 'vx': -0.4, 'vy': 0.0}])
    line = f'[commit_side] committed sides {c.sides()} info={c.commit_info()}'
    m = sp.LINE.search(line)
    assert m and sp.ast.literal_eval(m.group(2))[7]['side'] == -1.0


def test_candidate_ttc_is_scored_against_cv_and_has_no_commit_info(tmp_path):
    for i, seed in enumerate(SEEDS):
        trial(tmp_path, 'cv', seed, clean=False, contacts=1)
        trial(tmp_path, 'ttc', seed, clean=i < 7, contacts=0 if i < 7 else 2)
    r = sp.score(str(tmp_path), SEEDS, 'ttc')
    assert r['verdict'] == 'PASS' and r['arms']['ttc']['clean'] == 7 and r['cvc_commits'] == {}


def test_half_invalid_candidate_trials_are_inconclusive_wiring_not_a_fail(tmp_path):
    for i, seed in enumerate(SEEDS):
        trial(tmp_path, 'cv', seed, clean=False, contacts=1)
        trial(tmp_path, 'ttc', seed, clean=True, valid=i >= 4)
    r = sp.score(str(tmp_path), SEEDS, 'ttc')
    assert r['verdict'] == 'INCONCLUSIVE' and 'wiring' in r['note']
    assert sp.main([str(tmp_path), '--candidate', 'ttc']) == 3
