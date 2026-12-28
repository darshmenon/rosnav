"""export_scenarios output, and the copy shipped in ~/isaac-navigation/scenarios must equal it (skipped if absent)."""
import importlib.util
import json
import os

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'export_scenarios.py')
_spec = importlib.util.spec_from_file_location('export_scenarios', _S)
ex = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ex)
COPY = os.path.expanduser('~/isaac-navigation/scenarios/crossing_head_on_v1.json')


def test_build_is_deterministic_and_covers_both_kinds():
    a, b = ex.build(5), ex.build(5)
    assert a == b and len(a['trials']) == 10 and {t['kind'] for t in a['trials']} == {'crossing', 'head_on'}
    assert all(set(t) >= {'kind', 'seed', 'start', 'heading', 'speed', 'travel', 'goal'} for t in a['trials'])
    assert json.loads(json.dumps(a)) == a                         # JSON round trip changes nothing


def test_isaac_navigation_copy_matches_the_source(tmp_path):
    if not os.path.isfile(COPY):
        return
    assert json.load(open(COPY)) == ex.build(30)


def test_cli_writes_the_file(tmp_path):
    out = tmp_path / 's.json'
    assert ex.main([str(out), '--seeds', '3']) == 0
    assert len(json.load(open(out))['trials']) == 6
