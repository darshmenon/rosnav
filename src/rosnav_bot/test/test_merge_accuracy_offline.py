"""merge_accuracy_offline: PGM IO roundtrip and the offline merge study on a small synthetic map."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import merge_accuracy_offline as mao  # noqa: E402


def test_write_then_read_roundtrip(tmp_path):
    g = np.full((4, 6), -1, np.int8)
    g[0, 0] = 0
    g[1, 2] = 100
    y = mao.write_map(g, -1.0, 2.0, 0.1, str(tmp_path / 'm'))
    assert y.endswith('m.yaml')
    im = mao.read_pgm(str(tmp_path / 'm.pgm'))
    assert im.shape == (4, 6)
    assert im[0, 0] == 254 and im[1, 2] == 0 and im[3, 5] == 205   # row 0 = y min after read
    txt = open(y).read()
    assert 'resolution: 0.1' in txt and 'origin: [-1.0, 2.0, 0]' in txt and 'image: m.pgm' in txt


def test_read_pgm_skips_comment(tmp_path):
    p = tmp_path / 'c.pgm'
    p.write_bytes(b'P5\n# hi\n2 2\n255\n' + bytes([1, 2, 3, 4]))
    assert mao.read_pgm(str(p)).tolist() == [[3, 4], [1, 2]]


def room_yaml(tmp_path):
    from PIL import Image
    n = 100
    img = np.full((n, n), 254, np.uint8)
    img[0, :] = img[-1, :] = img[:, 0] = img[:, -1] = 0
    img[40:60, 50] = 0
    img[20, 20:80] = 0
    Image.fromarray(img).save(tmp_path / 'room.pgm')
    (tmp_path / 'room.yaml').write_text('image: room.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0]\nnegate: 0\n'
                                        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(tmp_path / 'room.yaml')


def test_run_zero_error_merge_scores_high(tmp_path):
    pytest.importorskip('scipy')
    pytest.importorskip('rclpy')   # map_merge_known imports rclpy at module level
    rows = mao.run(room_yaml(tmp_path), [(0.0, 0.0), (0.4, 0.0)])
    assert len(rows) == 2
    assert rows[0]['pose_err_m'] == 0.0
    assert rows[0]['f1'] > 0.8
    assert 0.0 <= rows[1]['precision'] <= 1.0
