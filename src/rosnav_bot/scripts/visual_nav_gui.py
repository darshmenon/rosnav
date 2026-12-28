#!/usr/bin/env python3
"""Visual Nav GUI: drive a camera-navigation robot by clicking, and see what it sees.

  ros2 run rosnav_bot visual_nav_gui.py            (live, needs the sim + click_goal:=true to act on camera clicks)
  python3 visual_nav_gui.py --demo                  (no ROS: synthetic frames, for a look at the layout)

  * Left: the robot camera (ORB features + TRACKING OK/WEAK/LOST overlay when `feature_viz:=true`).
    Click anywhere = go there (the depth under the click becomes the goal; needs `click_goal:=true`).
  * Right: the map with the robot, its trail, the goal and, optionally, the trackability overlay
    (green = camera tracks well, red = it lost features there). Click anywhere = go there.
  * Top: nav state, the speed limit the trackability map asks for, robot pose.  Buttons: Cancel, overlays.
The map drawing (`MapView`) is pure numpy/cv2 and unit-tested; Tk and ROS stay thin.
"""
import argparse
import base64
import math
import os
import sys
import threading
import time

import cv2
import numpy as np

BG, PANEL, FG, DIM = '#14171c', '#1d2229', '#e6e8eb', '#8b949e'
GOOD, WARN, BAD, ACC = '#3fb950', '#d29922', '#f85149', '#4fc3f7'


class MapView:
    """World <-> pixel transform and drawing for the map panel."""

    def __init__(self, w=480, h=480):
        self.w, self.h = w, h
        self.scale = 20.0           # px per metre
        self.x0 = self.y0 = 0.0     # world coords of the view's bottom-left corner

    def fit(self, grid):
        """Returns True if the grid had any known cell (and the view was fitted)."""
        """Fit the known part of an occupancy grid (dict: data, res, ox, oy) into the panel."""
        d = grid['data']
        ys, xs = np.nonzero(d >= 0)
        if xs.size == 0:
            return False
        r = grid['res']
        xmin, xmax = grid['ox'] + xs.min() * r, grid['ox'] + (xs.max() + 1) * r
        ymin, ymax = grid['oy'] + ys.min() * r, grid['oy'] + (ys.max() + 1) * r
        span = max(xmax - xmin, ymax - ymin, 4.0) + 2.0
        self.scale = min(self.w, self.h) / span
        self.x0 = (xmin + xmax) / 2 - self.w / 2 / self.scale
        self.y0 = (ymin + ymax) / 2 - self.h / 2 / self.scale
        return True

    def to_px(self, x, y):
        return int((x - self.x0) * self.scale), int(self.h - (y - self.y0) * self.scale)

    def to_world(self, px, py):
        return px / self.scale + self.x0, (self.h - py) / self.scale + self.y0

    def _layer(self, grid):
        """Resample a grid dict into view pixels -> int8 array (-1 outside/unknown)."""
        px, py = np.meshgrid(np.arange(self.w), np.arange(self.h))
        wx, wy = px / self.scale + self.x0, (self.h - py) / self.scale + self.y0
        col = ((wx - grid['ox']) / grid['res']).astype(int)
        row = ((wy - grid['oy']) / grid['res']).astype(int)
        h, w = grid['data'].shape
        ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        out = np.full((self.h, self.w), -1, np.int16)
        out[ok] = grid['data'][row[ok], col[ok]]
        return out

    def render(self, grid=None, track=None, pose=None, trail=(), goal=None):
        img = np.full((self.h, self.w, 3), (28, 23, 20), np.uint8)       # BGR of PANEL-ish
        m = None
        if grid is not None:
            m = self._layer(grid)
            img[m == 0] = (60, 52, 46)
            img[(m > 0) & (m < 100)] = (90, 80, 70)
            img[m >= 65] = (200, 190, 180)
        if track is not None:
            t = self._layer(track)
            seen = (t >= 0) & ((m == 0) if m is not None else True)   # only paint where the map says free
            if seen.any():
                red = np.clip(t[seen], 0, 100) / 100.0
                col = np.stack([60 * (1 - red), 200 * (1 - red) + 60 * red, 60 * (1 - red) + 230 * red], -1)
                img[seen] = (0.55 * img[seen] + 0.45 * col).astype(np.uint8)
        pts = [self.to_px(x, y) for x, y in trail]
        if len(pts) > 1:
            cv2.polylines(img, [np.array(pts, np.int32)], False, (251, 195, 79), 1, cv2.LINE_AA)
        if goal is not None:
            gx, gy = self.to_px(goal[0], goal[1])
            cv2.circle(img, (gx, gy), 9, (80, 81, 248), 2, cv2.LINE_AA)
            cv2.circle(img, (gx, gy), 2, (80, 81, 248), -1, cv2.LINE_AA)
        if pose is not None:
            x, y = self.to_px(pose[0], pose[1])
            tip = (int(x + math.cos(pose[2]) * 14), int(y - math.sin(pose[2]) * 14))
            cv2.circle(img, (x, y), 6, (235, 232, 230), -1, cv2.LINE_AA)
            cv2.arrowedLine(img, (x, y), tip, (235, 232, 230), 2, cv2.LINE_AA, tipLength=0.5)
        return img


def fit_image(img, w, h):
    """Letterbox `img` into w x h. Returns (picture, scale, ox, oy) so a click maps back to image pixels."""
    ih, iw = img.shape[:2]
    s = min(w / iw, h / ih)
    nw, nh = max(int(iw * s), 1), max(int(ih * s), 1)
    out = np.full((h, w, 3), (28, 23, 20), np.uint8)
    ox, oy = (w - nw) // 2, (h - nh) // 2
    out[oy:oy + nh, ox:ox + nw] = cv2.resize(img, (nw, nh))
    return out, s, ox, oy


def click_to_image_px(cx, cy, s, ox, oy, iw, ih):
    """Panel click -> image pixel, or None if it landed in the letterbox border."""
    u, v = (cx - ox) / s, (cy - oy) / s
    return (u, v) if 0 <= u < iw and 0 <= v < ih else None


def png_b64(bgr):
    return base64.b64encode(cv2.imencode('.png', bgr)[1].tobytes())


class Backend:
    """Latest robot data + the things the GUI can ask for. Live = ROS, demo = synthetic."""
    camera = None          # BGR ndarray
    grid = track = None    # dict(data, res, ox, oy)
    pose = None            # (x, y, yaw)
    speed_pct = None
    camera_state = None    # 'OK' / 'WEAK' / 'LOST' from the HUD of /features_image
    nav_state = 'no robot'
    log = ''
    trail = []

    def click_camera(self, u, v): ...
    def click_map(self, x, y): ...
    def cancel(self): ...
    def want_features(self, on): ...


def _find_repo_file(*rel):
    here = os.path.dirname(os.path.abspath(__file__))
    for base in (os.path.join(here, '..'), os.path.join(here, '..', '..', '..'), os.path.join(here, '..', 'share', 'rosnav_bot')):
        p = os.path.normpath(os.path.join(base, *rel))
        if os.path.exists(p):
            return p
    return None


def load_pgm_map(yaml_path):
    """Nav2 map yaml + pgm -> grid dict (0 free, 100 occupied, -1 unknown), row 0 = bottom."""
    import yaml
    from PIL import Image
    meta = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta['image'])).convert('L'))[::-1]
    p = (255 - img) / 255.0 if not meta.get('negate') else img / 255.0
    d = np.full(img.shape, -1, np.int16)
    d[p < meta.get('free_thresh', 0.196)] = 0
    d[p > meta.get('occupied_thresh', 0.65)] = 100
    return dict(data=d, res=float(meta['resolution']), ox=float(meta['origin'][0]), oy=float(meta['origin'][1]))


class DemoBackend(Backend):
    """Demo without ROS: real camera frames from a sim recording + the real cafe map.

    The camera pictures come from images/camera_nav_features.gif (a Gazebo cafe run with ORB tracking drawn on).
    The robot path and the 'lost tracking' patch are invented, but the trackability grid is filled by the real
    trackability_core code, so the picture is what the live GUI would show.
    """

    def __init__(self):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from trackability_core import TrackabilityGrid, frame_score
        self.t0 = time.time()
        self.frames = []
        gif = _find_repo_file('images', 'camera_nav_features.gif')
        if gif:
            from PIL import Image
            im = Image.open(gif)
            for i in range(im.n_frames):
                im.seek(i)
                self.frames.append(np.array(im.convert('RGB'))[..., ::-1].copy())
        ymlp = _find_repo_file('maps', 'map_cafe.yaml')
        self.grid = load_pgm_map(ymlp) if ymlp else None
        self.path = []
        if self.grid is not None:
            d = self.grid['data']
            free = (d == 0)
            run = lambda r: np.diff(np.flatnonzero(np.diff(np.r_[0, free[r].astype(int), 0]))).max() if free[r].any() else 0
            fr = np.flatnonzero(free.any(axis=1))
            mid = range(int(fr.min() + 0.35 * (fr.max() - fr.min())), int(fr.min() + 0.65 * (fr.max() - fr.min())))
            r = max(mid, key=run)      # a long free run through the middle of the room, not along a wall
            xs = np.flatnonzero(free[r])
            seg = xs[xs >= xs.min()]
            c0, c1 = int(seg.min()), int(seg.max())
            for c in list(range(c0, c1, 2)) + list(range(c1, c0, -2)):
                self.path.append((self.grid['ox'] + (c + .5) * self.grid['res'], self.grid['oy'] + (r + .5) * self.grid['res'],
                                  0.0 if len(self.path) < (c1 - c0) // 2 else math.pi))
            tg = TrackabilityGrid(size_m=40.0, resolution=0.1)       # world-centred, so feed world coordinates
            lo, hi = self.path[len(self.path) // 8][0], self.path[len(self.path) // 5][0]   # the lost-tracking patch
            for x, y, yaw in self.path:
                tg.update(x, y, yaw, frame_score('LOST' if lo <= x + 1.2 * math.cos(yaw) <= hi else 'OK'), reach=2.5)
            self.track = dict(data=tg.to_occupancy().astype(np.int16), res=tg.res, ox=-tg.half, oy=-tg.half)
        self.goal = None
        self.nav_state = 'driving to the goal'

    def poll(self):
        k = int((time.time() - self.t0) * 4)
        if self.path:
            x, y, yaw = self.path[(k // 2) % len(self.path)]
            self.pose = (x, y, yaw)
            self.trail = (self.trail + [(x, y)])[-300:]
            t = self.track
            col, row = int((x - t['ox']) / t['res']), int((y - t['oy']) / t['res'])
            v = t['data'][row, col] if 0 <= row < t['data'].shape[0] and 0 <= col < t['data'].shape[1] else -1
            self.speed_pct = 35.0 if v > 50 else 100.0
        if self.frames:
            self.camera = self.frames[k % len(self.frames)]
            self.camera_state = 'LOST' if (self.speed_pct or 100) < 50 else 'OK'
        else:
            self.camera = np.full((300, 400, 3), (60, 50, 44), np.uint8)
            cv2.putText(self.camera, 'no demo frames found', (80, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1)

    def click_camera(self, u, v):
        self.log = f'camera click ({u:.0f}, {v:.0f}) -> would publish camera/image_raw_mouse_left'

    def click_map(self, x, y):
        self.goal = (x, y)
        self.log = f'goal ({x:.2f}, {y:.2f})'

    def cancel(self):
        self.goal = None
        self.log = 'cancel requested'


class RosBackend(Backend):
    def __init__(self):
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import Point, PoseStamped
        from nav2_msgs.msg import SpeedLimit
        from nav_msgs.msg import OccupancyGrid
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from std_msgs.msg import Float32
        from tf2_ros import Buffer, TransformListener
        self.lock = threading.Lock()
        self.feat_on = True
        self._feat = self._raw = None
        self._feat_t = 0.0
        self.goal = None
        self.PoseStamped, self.Point, self.CancelGoal = PoseStamped, Point, CancelGoal
        rclpy.init()
        n = self.node = Node('visual_nav_gui')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf = Buffer()
        TransformListener(self.tf, n)
        n.create_subscription(Image, 'features_image', self._on_feat, qos_profile_sensor_data)
        n.create_subscription(Image, 'camera/image_raw', self._on_raw, qos_profile_sensor_data)
        n.create_subscription(OccupancyGrid, 'map', lambda m: self._grid('grid', m), latched)
        n.create_subscription(OccupancyGrid, 'trackability', lambda m: self._grid('track', m), latched)
        n.create_subscription(SpeedLimit, 'trackability_speed_limit',
                              lambda m: setattr(self, 'speed_pct', m.speed_limit), 10)
        n.create_subscription(Float32, 'track_quality', self._on_quality, 10)
        n.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status', self._on_status, 10)
        self.pub_click = n.create_publisher(Point, 'camera/image_raw_mouse_left', 10)
        self.pub_goal = n.create_publisher(PoseStamped, 'goal_pose', 10)
        self.cancel_cli = n.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
        self.nav_state = 'waiting for the robot'

    @staticmethod
    def _img(m):
        if m.encoding not in ('rgb8', 'bgr8'):
            return None
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return a[..., ::-1].copy() if m.encoding == 'rgb8' else a.copy()

    def _on_feat(self, m):
        self._feat, self._feat_t = self._img(m), time.time()

    def _on_quality(self, m):
        self.camera_state = 'OK' if m.data >= 0.99 else ('LOST' if m.data <= 0.01 else 'WEAK')
        self._quality_t = time.time()

    def _on_raw(self, m):
        self._raw = self._img(m)

    def _grid(self, name, m):
        d = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
        setattr(self, name, dict(data=d, res=m.info.resolution, ox=m.info.origin.position.x, oy=m.info.origin.position.y))

    def _on_status(self, m):
        names = {1: 'accepted', 2: 'driving to the goal', 3: 'cancelling', 4: 'goal reached', 5: 'cancelled', 6: 'FAILED'}
        self.nav_state = names.get(m.status_list[-1].status, '?') if m.status_list else 'idle'

    def poll(self):
        import rclpy
        if time.time() - getattr(self, '_quality_t', 0.0) > 2.0:
            self.camera_state = None      # stale: feature_viz not running
        self.camera = self._feat if (self.feat_on and self._feat is not None and time.time() - self._feat_t < 1.5) else self._raw
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
            yaw = math.atan2(2 * (t.rotation.w * t.rotation.z + t.rotation.x * t.rotation.y),
                             1 - 2 * (t.rotation.y ** 2 + t.rotation.z ** 2))
            self.pose = (t.translation.x, t.translation.y, yaw)
            if not self.trail or math.hypot(self.pose[0] - self.trail[-1][0], self.pose[1] - self.trail[-1][1]) > 0.1:
                self.trail = (self.trail + [self.pose[:2]])[-500:]
        except Exception:  # noqa: BLE001 - TF not up yet
            pass

    def click_camera(self, u, v):
        p = self.Point()
        p.x, p.y = float(u), float(v)
        self.pub_click.publish(p)
        self.goal = None      # the camera goal appears on /goal_pose only if click_goal:=true accepts it
        self.log = f'camera click ({u:.0f}, {v:.0f}) sent (click_goal:=true must be running)'

    def click_map(self, x, y):
        g = self.PoseStamped()
        g.header.frame_id = 'map'
        yaw = math.atan2(y - self.pose[1], x - self.pose[0]) if self.pose else 0.0
        g.pose.position.x, g.pose.position.y = x, y
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub_goal.publish(g)
        self.goal = (x, y)
        self.log = f'goal ({x:.2f}, {y:.2f}) sent'

    def cancel(self):
        if self.cancel_cli.service_is_ready():
            self.cancel_cli.call_async(self.CancelGoal.Request())   # all-zero request = cancel every goal
            self.log = 'cancel requested'
        else:
            self.log = 'cancel: Nav2 action server not available'
        self.goal = None

    def want_features(self, on):
        self.feat_on = on


def run_gui(backend, shot=None):
    import tkinter as tk
    root = tk.Tk()
    root.title('Visual Nav')
    root.configure(bg=BG)
    root.geometry('1180x640')
    CW, CH, MW, MH = 640, 480, 480, 480
    top = tk.Frame(root, bg=PANEL)
    top.pack(fill='x', padx=10, pady=(10, 6))
    chips = {}
    for key, title in (('nav', 'NAV'), ('track', 'TRACKING'), ('speed', 'SPEED LIMIT'), ('pose', 'POSE')):
        f = tk.Frame(top, bg=PANEL)
        f.pack(side='left', padx=14, pady=6)
        tk.Label(f, text=title, bg=PANEL, fg=DIM, font=('Helvetica', 8)).pack(anchor='w')
        chips[key] = tk.Label(f, text='-', bg=PANEL, fg=FG, font=('Helvetica', 13, 'bold'))
        chips[key].pack(anchor='w')
    mid = tk.Frame(root, bg=BG)
    mid.pack(padx=10)
    cam = tk.Label(mid, bg=PANEL, width=CW, height=CH, cursor='crosshair')
    cam.grid(row=0, column=0, padx=(0, 10))
    mapl = tk.Label(mid, bg=PANEL, width=MW, height=MH, cursor='crosshair')
    mapl.grid(row=0, column=1)
    tk.Label(mid, text='CAMERA  (click = go there)', bg=BG, fg=DIM, font=('Helvetica', 9)).grid(row=1, column=0, sticky='w')
    tk.Label(mid, text='MAP  (click = go there)', bg=BG, fg=DIM, font=('Helvetica', 9)).grid(row=1, column=1, sticky='w')
    bar = tk.Frame(root, bg=BG)
    bar.pack(fill='x', padx=10, pady=8)
    show_feat, show_track = tk.BooleanVar(value=True), tk.BooleanVar(value=True)
    tk.Button(bar, text='Cancel goal', bg=BAD, fg='white', relief='flat', padx=14, pady=4,
              command=backend.cancel).pack(side='left')
    for var, text, cb in ((show_feat, 'Feature overlay', lambda: backend.want_features(show_feat.get())),
                          (show_track, 'Trackability overlay', None)):
        tk.Checkbutton(bar, text=text, variable=var, command=cb, bg=BG, fg=FG, selectcolor=PANEL,
                       activebackground=BG, activeforeground=FG).pack(side='left', padx=14)
    msg = tk.Label(bar, text='', bg=BG, fg=ACC, anchor='e', font=('Helvetica', 9))
    msg.pack(side='right')

    mv = MapView(MW, MH)
    state = dict(cam=None, fitted=False, cam_img=None)

    def on_cam(e):
        if state['cam'] is not None and state['cam_img'] is not None:
            s, ox, oy = state['cam']
            ih, iw = state['cam_img'].shape[:2]
            p = click_to_image_px(e.x, e.y, s, ox, oy, iw, ih)
            if p:
                backend.click_camera(*p)

    def on_map(e):
        backend.click_map(*mv.to_world(e.x, e.y))

    cam.bind('<Button-1>', on_cam)
    mapl.bind('<Button-1>', on_map)

    def tick():
        backend.poll()
        state['n'] = state.get('n', 0) + 1
        if backend.grid is not None and (not state['fitted'] or state['n'] % 20 == 0):   # refit as SLAM grows the map
            state['fitted'] = mv.fit(backend.grid) or state['fitted']
        if backend.camera is not None:
            pic, s, ox, oy = fit_image(backend.camera, CW, CH)
            state['cam'], state['cam_img'] = (s, ox, oy), backend.camera
        else:
            pic = np.full((CH, CW, 3), (28, 23, 20), np.uint8)
            cv2.putText(pic, 'waiting for camera/image_raw', (150, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (160, 150, 140), 1, cv2.LINE_AA)
        cam.img = tk.PhotoImage(data=png_b64(pic))   # keep a reference or Tk drops the picture
        cam.configure(image=cam.img)
        mimg = mv.render(backend.grid, backend.track if show_track.get() else None, backend.pose, backend.trail, backend.goal)
        mapl.img = tk.PhotoImage(data=png_b64(mimg))
        mapl.configure(image=mapl.img)
        chips['nav'].configure(text=backend.nav_state, fg=BAD if 'FAIL' in backend.nav_state else GOOD)
        st = (backend.camera_state or '-')
        chips['track'].configure(text=st, fg={'OK': GOOD, 'WEAK': WARN, 'LOST': BAD}.get(st, FG))
        sp = backend.speed_pct
        chips['speed'].configure(text='-' if sp is None else f'{sp:.0f}%', fg=FG if sp is None or sp > 70 else WARN)
        p = backend.pose
        chips['pose'].configure(text='-' if p is None else f'{p[0]:.1f}, {p[1]:.1f}  {math.degrees(p[2]):.0f}°')
        msg.configure(text=backend.log)
        root.after(100, tick)

    tick()
    if shot:
        root.after(1500, lambda: (root.update(), open(shot + '.id', 'w').write(str(root.winfo_id()))))
        root.after(6000, root.destroy)
    root.mainloop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--demo', action='store_true', help='synthetic data, no ROS')
    ap.add_argument('--shot', help='demo only: write the window id to PATH.id after 1.5 s, close after 6 s')
    a = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    run_gui(DemoBackend() if a.demo else RosBackend(), a.shot)


if __name__ == '__main__':
    main()
