#!/usr/bin/env python3
"""Feature extraction + tracking overlay for visual-SLAM demos (and an mp4 recorder).

Subscribes to the robot camera (+ optionally the depth-built /scan_raw), runs ORB on every frame,
matches it to the previous frame (ratio test + RANSAC on the fundamental matrix) and draws:
  * all keypoints (grey), tracked keypoints (green) with motion tracks, rejected matches (red)
  * a HUD: keypoints, tracked, inlier %, sharpness, and a TRACKING OK / WEAK / LOST state
  * a bird's-eye mini-map of the camera scan (what Nav2 sees when scan_source:=camera)
It republishes the picture on `features_image` and, if `video_path` is set, writes an mp4 with ffmpeg.
This shows WHY a visual SLAM loses track (blank wall, blur) instead of just that it did.
"""
import math
import subprocess

import numpy as np

KP_OK = 150          # same floor slam_doctor uses for "feature-poor"
INLIER_OK = 0.5
MIN_TRACKED_WEAK = 25


def tracking_state(n_kp, n_tracked, inlier_frac):
    """'OK' / 'WEAK' / 'LOST' from one frame's numbers (pure, unit-tested)."""
    if n_tracked < 8:
        return 'LOST'
    if n_kp < KP_OK or n_tracked < MIN_TRACKED_WEAK or inlier_frac < INLIER_OK:
        return 'WEAK'
    return 'OK'


def match_frames(cv2, kp0, des0, kp1, des1, ratio=0.75):
    """Ratio-test matches + fundamental-matrix RANSAC. -> (inlier pairs, outlier pairs) as (p0, p1) lists."""
    if des0 is None or des1 is None or len(kp0) < 8 or len(kp1) < 8:
        return [], []
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    good = [m[0] for m in bf.knnMatch(des0, des1, k=2)
            if len(m) == 2 and m[0].distance < ratio * m[1].distance]
    if len(good) < 8:
        return [], [(kp0[m.queryIdx].pt, kp1[m.trainIdx].pt) for m in good]
    p0 = np.float32([kp0[m.queryIdx].pt for m in good])
    p1 = np.float32([kp1[m.trainIdx].pt for m in good])
    _, mask = cv2.findFundamentalMat(p0, p1, cv2.FM_RANSAC, 1.5, 0.99)
    if mask is None:
        return [], list(zip(map(tuple, p0), map(tuple, p1)))
    mask = mask.ravel().astype(bool)
    return (list(zip(map(tuple, p0[mask]), map(tuple, p1[mask]))),
            list(zip(map(tuple, p0[~mask]), map(tuple, p1[~mask]))))


def draw_overlay(cv2, bgr, kps, inl, out, state, stats):
    img = bgr.copy()
    for k in kps:
        cv2.circle(img, (int(k.pt[0]), int(k.pt[1])), 2, (170, 170, 170), -1)
    for a, b in out:
        cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), (60, 60, 230), 1)
    for a, b in inl:
        cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), (60, 220, 60), 1)
        cv2.circle(img, (int(b[0]), int(b[1])), 3, (60, 220, 60), -1)
    colour = {'OK': (60, 200, 60), 'WEAK': (0, 200, 240), 'LOST': (60, 60, 230), 'INIT': (200, 200, 200)}[state]
    cv2.rectangle(img, (0, 0), (img.shape[1], 26), (20, 20, 20), -1)
    cv2.putText(img, f"{state}  kp {stats['kp']}  tracked {stats['tracked']}  inliers {stats['inl']:.0%}  "
                f"sharp {stats['sharp']:.0f}", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    return img


def scan_minimap(cv2, ranges, angle_min, inc, size=160, rmax=6.0):
    """Bird's-eye picture of a LaserScan, robot at the bottom centre, forward = up."""
    m = np.full((size, size, 3), 25, np.uint8)
    cx, cy, sc = size // 2, size - 8, (size - 16) / rmax
    cv2.circle(m, (cx, cy), 3, (255, 255, 255), -1)
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0:
            continue
        a = angle_min + i * inc
        x, y = int(cx - math.sin(a) * r * sc), int(cy - math.cos(a) * r * sc)
        if 0 <= x < size and 0 <= y < size:
            cv2.circle(m, (x, y), 1, (60, 200, 255), -1)
    cv2.putText(m, 'camera scan', (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1, cv2.LINE_AA)
    return m


def main():
    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import Float32

    class Viz(Node):
        def __init__(self):
            super().__init__('feature_track_viz')
            p = self.declare_parameter
            p('image_topic', 'camera/image_raw')
            p('scan_topic', 'scan_raw')
            p('video_path', '')
            p('fps', 10.0)
            p('max_features', 800)
            self.orb = cv2.ORB_create(nfeatures=int(self.get_parameter('max_features').value), fastThreshold=7)
            self.prev = None
            self.scan = None
            self.ff = None
            self.n = 0
            self.pub = self.create_publisher(Image, 'features_image', 1)
            # 1.0 OK / 0.5 WEAK / 0.0 LOST: frontier_explorer's track_blind_weight learns where the camera was blind from it
            self.quality_pub = self.create_publisher(Float32, 'track_quality', 5)
            self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_img, qos_profile_sensor_data)
            self.create_subscription(LaserScan, self.get_parameter('scan_topic').value, self.on_scan, qos_profile_sensor_data)
            self.get_logger().info(f'feature_track_viz: {self.get_parameter("image_topic").value}'
                                   f' -> features_image, video "{self.get_parameter("video_path").value}"')

        def on_scan(self, m):
            self.scan = m

        def on_img(self, msg):
            if msg.encoding not in ('rgb8', 'bgr8'):
                return
            raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            rgb = raw.reshape(msg.height, msg.width, 3)
            bgr = rgb[..., ::-1].copy() if msg.encoding == 'rgb8' else rgb.copy()
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            kps, des = self.orb.detectAndCompute(gray, None)
            inl, out = [], []
            if self.prev is not None:
                inl, out = match_frames(cv2, self.prev[0], self.prev[1], kps, des)
            self.prev = (kps, des)
            tot = len(inl) + len(out)
            stats = {'kp': len(kps), 'tracked': len(inl), 'inl': (len(inl) / tot) if tot else 0.0,
                     'sharp': float(cv2.Laplacian(gray, cv2.CV_64F).var())}
            state = 'INIT' if tot == 0 and self.n == 0 else tracking_state(stats['kp'], stats['tracked'], stats['inl'])
            if state != 'INIT':
                self.quality_pub.publish(Float32(data={'OK': 1.0, 'WEAK': 0.5, 'LOST': 0.0}[state]))
            img = draw_overlay(cv2, bgr, kps, inl, out, state, stats)
            if self.scan is not None:
                mini = scan_minimap(cv2, list(self.scan.ranges), self.scan.angle_min, self.scan.angle_increment)
                h, w = mini.shape[:2]
                img[img.shape[0] - h - 4:img.shape[0] - 4, img.shape[1] - w - 4:img.shape[1] - 4] = mini
            out_msg = Image()
            out_msg.header = msg.header
            out_msg.height, out_msg.width, out_msg.encoding = img.shape[0], img.shape[1], 'bgr8'
            out_msg.step = img.shape[1] * 3
            out_msg.data = img.tobytes()
            self.pub.publish(out_msg)
            path = str(self.get_parameter('video_path').value)
            if path:
                if self.ff is None:
                    self.ff = subprocess.Popen(
                        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                         '-s', f'{img.shape[1]}x{img.shape[0]}', '-r', str(self.get_parameter('fps').value),
                         '-i', '-', '-an', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', '-preset', 'veryfast',
                         # fragmented mp4: still playable if the run is killed before the file is closed
                         '-movflags', '+frag_keyframe+empty_moov+default_base_moof', path],
                        stdin=subprocess.PIPE)
                try:
                    self.ff.stdin.write(img.tobytes())
                except BrokenPipeError:
                    self.ff = None
            self.n += 1
            if self.n % 50 == 1:
                self.get_logger().info(f'frame {self.n}: {state} kp={stats["kp"]} tracked={stats["tracked"]} '
                                       f'inliers={stats["inl"]:.0%}')

        def close(self):
            if self.ff is not None and self.ff.stdin:
                self.ff.stdin.close()
                self.ff.wait(timeout=30)

    rclpy.init()
    node = Viz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
