import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import feature_track_viz as f  # noqa: E402

cv2 = pytest.importorskip('cv2')


def _textured(seed=0):
    rng = np.random.default_rng(seed)
    img = (rng.random((240, 320)) * 255).astype(np.uint8)
    return cv2.GaussianBlur(img, (3, 3), 0)


def test_tracking_state_thresholds():
    assert f.tracking_state(500, 200, 0.9) == 'OK'
    assert f.tracking_state(100, 200, 0.9) == 'WEAK'      # few keypoints
    assert f.tracking_state(500, 20, 0.9) == 'WEAK'       # few tracked
    assert f.tracking_state(500, 200, 0.2) == 'WEAK'      # mostly outliers
    assert f.tracking_state(500, 3, 0.9) == 'LOST'


def test_shifted_image_tracks_with_inliers():
    a = _textured()
    b = np.roll(a, 6, axis=1)
    orb = cv2.ORB_create(nfeatures=600, fastThreshold=7)
    k0, d0 = orb.detectAndCompute(a, None)
    k1, d1 = orb.detectAndCompute(b, None)
    inl, out = f.match_frames(cv2, k0, d0, k1, d1)
    assert len(inl) > 20 and len(inl) > len(out)


def test_blank_wall_is_lost():
    blank = np.full((240, 320), 120, np.uint8)
    orb = cv2.ORB_create(nfeatures=600, fastThreshold=7)
    k, d = orb.detectAndCompute(blank, None)
    inl, out = f.match_frames(cv2, k, d, k, d)
    assert f.tracking_state(len(k), len(inl), 0.0) == 'LOST'


def test_minimap_draws_points():
    m = f.scan_minimap(cv2, [2.0] * 21, -0.5, 0.05)
    assert m.shape == (160, 160, 3) and (m[..., 2] > 200).any()
