#!/usr/bin/env python3
"""Offline 3D render of a heightmap world (no sim, no ROS): shaded terrain surface, optional robot path overlay.

  python3 render_terrain_3d.py --model models/rough_terrain/model.sdf --height models/rough_terrain/materials/textures/height.png \
      --crop 24 --out images/rough_terrain_3d.png [--path path.csv]   # path.csv: x,y columns in world metres

The heightmap PNG is mapped to [0, size_z] over size_x x size_y, centred on the world origin, image row 0 at +y (as Gazebo draws it).
"""
import argparse
import re

import os

import matplotlib
matplotlib.use('Agg')
import mpl_toolkits  # an old system mpl_toolkits can shadow the pip matplotlib's own mplot3d: prefer the matching one
_mine = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
if os.path.isdir(os.path.join(_mine, 'mplot3d')) and _mine not in mpl_toolkits.__path__:
    mpl_toolkits.__path__.insert(0, _mine)
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402,F401
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LightSource  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402
from PIL import Image, ImageChops  # noqa: E402


def trim(path, margin=20):
    """Cut the white border matplotlib leaves around a 3D axes (bbox_inches='tight' clips the z label)."""
    im = Image.open(path).convert('RGB')
    l, t, r, b = ImageChops.difference(im, Image.new('RGB', im.size, 'white')).getbbox()
    im.crop((max(l - margin, 0), max(t - margin, 0), min(r + margin, im.width), min(b + margin, im.height))).save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', required=True); ap.add_argument('--height', required=True)
    ap.add_argument('--crop', type=float, default=30.0, help='half-width of the area to draw around the origin (m)')
    ap.add_argument('--out', required=True); ap.add_argument('--path')
    ap.add_argument('--world', help='world .world file: draw its rock_* spheres on the terrain')
    ap.add_argument('--cx', type=float, default=0.0); ap.add_argument('--cy', type=float, default=0.0, help='centre of the drawn area (m)')
    ap.add_argument('--elev', type=float, default=38); ap.add_argument('--azim', type=float, default=-60)
    a = ap.parse_args()
    sx, sy, sz = map(float, re.search(r'<size>\s*([\d.]+)\s+([\d.]+)\s+([\d.]+)\s*</size>', open(a.model).read()).groups())
    h = np.asarray(Image.open(a.height).convert('L'), float)[::-1] / 255.0 * sz  # Gazebo: image row 0 is +y
    n = h.shape[0]
    xs = np.linspace(-sx / 2, sx / 2, n); ys = np.linspace(-sy / 2, sy / 2, n)
    i = (np.abs(xs - a.cx) <= a.crop); j = (np.abs(ys - a.cy) <= a.crop)
    X, Y = np.meshgrid(xs[i], ys[j])
    Z = h[np.ix_(j, i)]
    ls = LightSource(azdeg=315, altdeg=40)
    rgb = ls.shade(Z, cmap=plt.cm.terrain, vert_exag=1.0, blend_mode='soft')
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    ax = fig.add_subplot(111, projection='3d')
    ax.plot_surface(X, Y, Z, facecolors=rgb, rstride=1, cstride=1, linewidth=0, antialiased=False, shade=False)
    if a.world:  # rocks: static spheres named rock_*, pose x y z ...; radius from the sphere geometry
        for m in re.finditer(r'<model name="rock_\d+">.*?<pose>([-\d.]+) ([-\d.]+) ([-\d.]+).*?<radius>([\d.]+)</radius>', open(a.world).read(), re.S):
            rx, ry, rz, rr = map(float, m.groups())
            if abs(rx - a.cx) <= a.crop and abs(ry - a.cy) <= a.crop:
                ax.scatter(rx, ry, rz + rr, color='#3b3a39', s=(rr * 260) ** 1.6 / 9, depthshade=False, edgecolor='k', linewidth=0.4)
    if a.path:
        p = np.loadtxt(a.path, delimiter=',', ndmin=2)[:, :2]
        pz = np.array([Z[np.abs(Y[:, 0] - y).argmin(), np.abs(X[0, :] - x).argmin()] for x, y in p]) + 0.4
        ax.plot(p[:, 0], p[:, 1], pz, color='#d62728', lw=3)
        ax.scatter(p[0, 0], p[0, 1], pz[0], color='#2ca02c', s=60); ax.scatter(p[-1, 0], p[-1, 1], pz[-1], color='#d62728', s=60)
    ax.set_box_aspect((1, 1, 0.35 * sz / max(a.crop, 1e-6) * 3))
    ax.view_init(elev=a.elev, azim=a.azim)
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_zlabel('height (m)')
    ax.zaxis.set_major_locator(MaxNLocator(2))  # flat terrain squashes the z axis: more ticks overlap
    ax.set_title(f'{a.model.split("/")[-2]}: heightmap {sx:.0f} m, relief {sz:.1f} m (drawn {2 * a.crop:.0f} m square)')
    fig.tight_layout(); fig.savefig(a.out)
    trim(a.out)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
