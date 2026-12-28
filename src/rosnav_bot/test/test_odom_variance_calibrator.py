import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from odom_variance_calibrator import link_errors, recommend_variance  # noqa: E402


def _arc(n=3000, v=0.3, w=0.2, dt=0.02):
    t = np.arange(n) * dt
    yaw = w * t
    x = np.cumsum(v * np.cos(yaw) * dt)
    y = np.cumsum(v * np.sin(yaw) * dt)
    return np.stack([t, x, y, yaw], 1)


def test_identical_trajectories_have_zero_error():
    gt = _arc()
    lin, ang = link_errors(gt, gt, 0.1)
    assert lin.size > 100 and lin.max() < 1e-9 and ang.max() < 1e-9


def test_frame_offset_between_odom_and_reference_is_ignored():
    gt = _arc()
    c, s = math.cos(1.0), math.sin(1.0)
    ref = gt.copy()
    ref[:, 1] = c * gt[:, 1] - s * gt[:, 2] + 5.0
    ref[:, 2] = s * gt[:, 1] + c * gt[:, 2] - 2.0
    ref[:, 3] = gt[:, 3] + 1.0
    lin, _ = link_errors(gt, ref, 0.1)
    assert lin.max() < 1e-9


def test_injected_link_noise_is_recovered_and_gives_expected_variance():
    rng = np.random.default_rng(1)
    gt = _arc()
    est = gt.copy()
    # per-sample odometry error: random walk with known per-link size (links ~0.1 m = ~17 samples at 0.006 m/sample)
    est[:, 1] += np.cumsum(rng.normal(0, 0.004, len(gt)))
    est[:, 2] += np.cumsum(rng.normal(0, 0.004, len(gt)))
    lin, _ = link_errors(est, gt, 0.1)
    p99 = float(np.quantile(lin, 0.99))
    assert 0.01 < p99 < 0.06
    var = recommend_variance(lin, 0.99, 3.0, floor=1e-6, cap=1.0)
    assert abs(var - (p99 / 3) ** 2) < 1e-12


def test_variance_is_clipped_and_needs_data():
    assert recommend_variance(np.zeros(100)) == 0.001                      # floor
    assert recommend_variance(np.full(100, 5.0)) == 0.1                    # cap
    assert math.isnan(recommend_variance(np.ones(5)))                      # too few links


def test_slip_burst_raises_the_recommendation_more_than_the_mean_does():
    rng = np.random.default_rng(2)
    calm = np.abs(rng.normal(0, 0.01, 500))
    bursty = calm.copy()
    bursty[:10] = 0.12                                                     # a few slip links, like the 9.8 cm one
    assert recommend_variance(bursty, floor=1e-6) > 5 * recommend_variance(calm, floor=1e-6)
