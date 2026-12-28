"""summarize_vslam_variants: log scraping helpers and markdown table output."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import summarize_vslam_variants as sv  # noqa: E402


def test_last_picks_final_match_and_default():
    assert sv.last(r'coverage=([\d.]+)%', 'coverage=10.5% x coverage=42%', float) == 42.0
    assert sv.last(r'n=(\d+)', 'nothing', int, 7) == 7
    assert sv.last(r'n=(\d+)', 'n=3 n=9', int) == 9


def test_read_pgm(tmp_path):
    p = tmp_path / 'a.pgm'
    p.write_bytes(b'P5\n# c\n3 2\n255\n' + bytes([205, 0, 254, 205, 205, 1]))
    im = sv.read_pgm(str(p))
    assert im.shape == (2, 3) and int(np.count_nonzero(im != 205)) == 3


def run(tmp_path, monkeypatch, variants):
    md = tmp_path / 'out.md'
    monkeypatch.setattr(sys, 'argv', ['x', str(tmp_path), 'cafe', str(md), *variants])
    sv.main()
    return md.read_text()


def test_table_with_logs(tmp_path, monkeypatch):
    (tmp_path / 'A.log').write_text('coverage=12.0%\ncoverage=55.5%\nrate=1.50Hz\nslam_debug_map msgs=30\n'
                                    'graph_jumps=2\nmax_jump=0.40m\nMAP RESIZED/SHIFTED\nMAP RESIZED/SHIFTED\n'
                                    'loop_closures=4\nrtab_nodes=120\nSLAM_UNSTABLE\nGoal succeeded\nGoal succeeded\n')
    (tmp_path / 'A.acc.log').write_text('rmse=0.123m max_err=0.456m')
    (tmp_path / 'A.nudges').write_text('3\n')
    (tmp_path / 'map_A.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([205, 0, 254, 205]))
    md = run(tmp_path, monkeypatch, ['A'])
    row = [l for l in md.splitlines() if l.startswith('| vslam A')][0]
    cells = [c.strip() for c in row.strip('|').split('|')]
    assert cells[1:] == ['55.5', '2', '30', '1.50', '2', '2', '0.40', '4', '120', '1', '0.123', '0.456', '3', '2']


def test_missing_logs_give_na_and_orb_label(tmp_path, monkeypatch):
    md = run(tmp_path, monkeypatch, ['D', 'O-fast'])
    assert '2d slam_toolbox (lidar)' in md and 'orbslam3 (fast)' in md
    assert 'n/a' in md and '| ? |' in md
    assert md.startswith('# SLAM variant benchmark')
