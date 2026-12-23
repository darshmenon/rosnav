#!/usr/bin/env python3
"""z_drift_report: compare the SLAM/odometry z against the true Gazebo z from two CSVs (offline).

Why: on a heightmap a SLAM z that reads 0.8 m on flat ground is drift, not a climb (todo.md, rough-terrain notes).
Truth CSV comes from gz_pose_log.py. It has two clocks: t (wall seconds since the logger started) and sim_t (sim time).
The estimate CSV needs columns t,z. If its t is sim time (ROS stamps with use_sim_time), pass --sim-time so it is matched
against sim_t; never compare sim stamps with wall t, they diverge whenever the real-time factor is not 1. Without
--sim-time, t is wall seconds in the truth's clock, or both start at 0 with --relative.

  python3 z_drift_report.py truth.csv est.csv [--sim-time | --relative] [--max-drift 0.15]
Prints max/mean absolute z error, the drift at the end, and 'DRIFT' if the max error exceeds --max-drift (exit 1).
Z is compared after removing the offset at the first sample, since the estimate starts at 0 in its own frame."""
from __future__ import annotations

import argparse
import csv
import sys

import numpy as np


def load_cols(path, cols):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    missing = [c for c in cols if not rows or c not in rows[0]]
    if not missing:
        rows = [r for r in rows if all(r[c] not in ('', None) for c in cols)]   # sim_t is blank before the first stamp
        missing = [] if rows else list(cols)
    if missing:
        raise ValueError(f'{path}: missing column(s) {missing}')
    return [np.array([float(r[c]) for r in rows]) for c in cols]


def z_drift(t_truth, z_truth, t_est, z_est, relative=False):
    """Return dict(max_abs, mean_abs, end, n). Estimate times outside the truth span are dropped."""
    t_truth, z_truth = np.asarray(t_truth, float), np.asarray(z_truth, float)
    t_est, z_est = np.asarray(t_est, float), np.asarray(z_est, float)
    if len(t_truth) < 2 or len(t_est) < 1:
        raise ValueError('need >=2 truth samples and >=1 estimate sample')
    o = np.argsort(t_truth)
    t_truth, z_truth = t_truth[o], z_truth[o]
    if relative:
        t_truth = t_truth - t_truth[0]
        t_est = t_est - t_est[0]
    keep = (t_est >= t_truth[0]) & (t_est <= t_truth[-1])
    if not keep.any():
        raise ValueError('no estimate samples fall inside the truth time span (clocks differ? try --relative)')
    t_est, z_est = t_est[keep], z_est[keep]
    zt = np.interp(t_est, t_truth, z_truth)
    err = (z_est - z_est[0]) - (zt - zt[0])
    return dict(max_abs=float(np.max(np.abs(err))), mean_abs=float(np.mean(np.abs(err))), end=float(err[-1]), n=int(len(err)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('truth')
    ap.add_argument('est')
    clock = ap.add_mutually_exclusive_group()
    clock.add_argument('--relative', action='store_true', help='both series start at t=0 (same clock rate)')
    clock.add_argument('--sim-time', action='store_true', help='estimate t is sim time; match it against truth sim_t')
    ap.add_argument('--max-drift', type=float, default=0.15)
    a = ap.parse_args(argv)
    tt, zt = load_cols(a.truth, ['sim_t' if a.sim_time else 't', 'z'])
    te, ze = load_cols(a.est, ['t', 'z'])
    r = z_drift(tt, zt, te, ze, a.relative)
    bad = r['max_abs'] > a.max_drift
    print(f"z error vs Gazebo truth over {r['n']} samples: max {r['max_abs']:.3f} m  mean {r['mean_abs']:.3f} m  "
          f"end {r['end']:+.3f} m  -> {'DRIFT' if bad else 'ok'}")
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
