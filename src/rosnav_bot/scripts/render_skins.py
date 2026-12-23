#!/usr/bin/env python3
"""Offline 3/4-view renders of the Husky and MiR100 chassis meshes (no sim needed).
Output: assets/skins/skins_compare.png"""
import os, numpy as np, trimesh
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
M = os.path.join(ROOT, 'src', 'rosnav_bot', 'meshes')
SKINS = [('Husky A200', [('husky/visual/base_link.stl', 0.55), ('husky/visual/top_chassis.stl', 0.55),
                         ('husky/visual/top_plate.stl', 0.55)], '#6b6f73'),
         ('MiR100', [('mir100/visual/mir_100_base.stl', 0.61)], '#d9dde0')]

def shade(mesh, base, light=np.array([0.4, -0.5, 0.8])):
    n = mesh.face_normals; l = light / np.linalg.norm(light)
    k = 0.35 + 0.65 * np.clip(n @ l, 0, 1)
    c = np.array(matplotlib.colors.to_rgb(base))
    return np.clip(k[:, None] * c, 0, 1)

def view(az, el):
    """rows: screen x, screen y (up), depth (larger = farther from the camera)."""
    a, e = np.radians(az), np.radians(el)
    rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, np.sin(e), np.cos(e)], [0, np.cos(e), -np.sin(e)]])
    return rx @ rz

R = view(-50, 28)
fig, axes = plt.subplots(1, 2, figsize=(12, 5), dpi=150)
for ax, (name, parts, col) in zip(axes, SKINS):
    tris, cols, depth = [], [], []
    for f, sc in parts:
        m = trimesh.load(os.path.join(M, f)); m.apply_scale(sc)
        v = m.vertices @ R.T
        keep = (m.face_normals @ R.T)[:, 2] < 0.05 + 1   # keep all, painter handles order
        sh = shade(m, col)
        for fi, f3 in enumerate(m.faces):
            if (m.face_normals[fi] @ R.T)[2] > 0:   # back-face
                continue
            t = v[f3]; tris.append(t[:, :2]); cols.append(sh[fi]); depth.append(t[:, 2].mean())
    o = np.argsort(depth)[::-1]
    ax.add_collection(PolyCollection([tris[i] for i in o], facecolors=[cols[i] for i in o],
                                     edgecolors=[cols[i] for i in o], linewidths=0.2))
    pts = np.vstack(tris); lo, hi = pts.min(0), pts.max(0); c = (lo + hi) / 2; r = (hi - lo).max() / 2 * 1.08
    ax.set_xlim(c[0]-r, c[0]+r); ax.set_ylim(c[1]-r, c[1]+r); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(name)
out = os.path.join(ROOT, 'assets', 'skins', 'skins_compare.png')
fig.savefig(out, bbox_inches='tight', facecolor='white'); print(out)
