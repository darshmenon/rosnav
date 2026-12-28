"""Costmap layer attribution (pure numpy)."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import costmap_layer_attribution as ca  # noqa: E402


def layers():
    s = np.array([[0, 254, 255], [0, 0, 255]])
    o = np.array([[0, 254, 255], [100, 0, 255]])
    i = np.array([[50, 200, 255], [100, 30, 255]])
    return {'static': s, 'obstacle': o, 'inflation': i}


def test_merge_max_and_unknown():
    m = ca.merge_max(layers())
    assert m[0, 1] == 254 and m[1, 0] == 100 and m[0, 2] == 255
    assert m[0, 0] == 50


def test_unknown_skipped_when_other_known():
    m = ca.merge_max({'a': np.array([[255]]), 'b': np.array([[10]])})
    assert m[0, 0] == 10


def test_cell_attribution_tie_and_sole():
    r = ca.cell_attribution(layers(), 1, 0)
    assert r['lethal'] and r['contributors'] == ['static', 'obstacle'] and r['sole_cause'] is None
    r = ca.cell_attribution(layers(), 0, 0)
    assert r['sole_cause'] == 'inflation' and not r['lethal']
    r = ca.cell_attribution(layers(), 0, 1, high=90)
    assert r['high'] and r['contributors'] == ['obstacle', 'inflation']


def test_unknown_cell_has_no_cause():
    r = ca.cell_attribution(layers(), 2, 0)
    assert r['master'] == 255 and r['contributors'] == []


def test_lethal_share():
    r = ca.lethal_share(layers())
    assert r['cells'] == 1
    assert r['layers']['static']['share_any'] == 1.0 and r['layers']['static']['share_sole'] == 0.0
    assert r['layers']['inflation']['any'] == 0
    r2 = ca.lethal_share(layers(), high=100)
    assert r2['cells'] == 2 and r2['layers']['inflation']['any'] == 1


def test_no_lethal_cells_zero_share():
    r = ca.lethal_share({'a': np.zeros((2, 2))})
    assert r['cells'] == 0 and r['layers']['a']['share_any'] == 0.0


def test_bad_input():
    with pytest.raises(ValueError):
        ca.merge_max({'a': np.zeros((2, 2)), 'b': np.zeros((3, 3))})
    with pytest.raises(ValueError):
        ca.merge_max({})
    with pytest.raises(IndexError):
        ca.cell_attribution(layers(), 9, 9)


def test_cli(tmp_path, capsys):
    p = tmp_path / 'l.json'
    p.write_text(json.dumps({k: v.tolist() for k, v in layers().items()}))
    assert ca.main([str(p), '--cell', '1', '0']) == 0
    out = json.loads(capsys.readouterr().out)
    assert out['cell']['lethal'] and 'share' not in out
    assert ca.main([str(tmp_path / 'missing.json')]) == 2
