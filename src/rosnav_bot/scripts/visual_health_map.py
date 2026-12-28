#!/usr/bin/env python3
"""
visual_health_map.py - learned "tracking health" map published as a SpeedFilter mask.

Camera-based SLAM loses tracking where the picture is poor: blank walls, dark
or blown-out areas, motion blur. This node learns *where* that happens and
lets Nav2 slow down there, using the same SpeedFilter wiring as
camera_terrain_speed_mask.py (base=100 / multiplier=-1 mask convention, no
new Nav2 plugin).

Two things feed one persistent map-frame grid:

1. Predicted health. Every colour frame gets a 0..1 score from three cheap
   signals (corner count, Laplacian variance, mean grey level). The score is
   blended into the cell under the robot with an exponential moving average.
2. Observed loss. When the tracker reports it lost tracking (a std_msgs/Bool
   on `lost_topic`, True = lost), the cells around the robot get a loss
   penalty that decays slowly, so a place that really lost tracking stays
   marked even if its frames looked fine (e.g. a reflective floor).

Where either signal says "bad" the mask asks for a lower speed; cells never
visited stay at full speed (no data = unrestricted, like the terrain mask).
The grid can be saved and reloaded (`state_path`), so a second run starts with
what the first one learned.

Best-effort heuristic: the thresholds are starting points, not tuned on a real
camera, and there is no ground truth that a slower pass keeps tracking.
"""
import math
import os

import numpy as np

_CIRCLE = [(0, 3), (1, 3), (2, 2), (3, 1), (3, 0), (3, -1), (2, -2), (1, -3),
           (0, -3), (-1, -3), (-2, -2), (-3, -1), (-3, 0), (-3, 1), (-2, 2), (-1, 3)]


def corner_count(gray, threshold=20, arc=9):
    """Pixels with `arc` contiguous ring pixels all brighter or all darker than the centre by `threshold`."""
    g = np.asarray(gray, np.int16)
    h, w = g.shape
    if h < 8 or w < 8:
        return 0
    c = g[3:h - 3, 3:w - 3]
    ring = [g[3 + dy:h - 3 + dy, 3 + dx:w - 3 + dx] for dx, dy in _CIRCLE]
    hit = np.zeros(c.shape, bool)
    for sign in (1, -1):
        b = np.stack([(sign * (r - c)) > threshold for r in ring])
        bb = np.concatenate([b, b[:arc - 1]])
        for s in range(16):
            run = bb[s]
            for k in range(1, arc):
                run = run & bb[s + k]
            hit |= run
    return int(hit.sum())


def frame_health(gray, corners_ok=300, blur_ok=100.0, dark=40.0, bright=215.0, stride=2):
    """0..1 score of how trackable one grey image is: the worst of corner, sharpness and exposure scores."""
    g = np.asarray(gray, float)[::stride, ::stride]
    n = corner_count(g)
    corner_s = min(1.0, n / (corners_ok / (stride * stride)))
    lap = g[1:-1, :-2] + g[1:-1, 2:] + g[:-2, 1:-1] + g[2:, 1:-1] - 4 * g[1:-1, 1:-1]
    blur_s = min(1.0, float(lap.var()) / blur_ok)
    m = float(g.mean())
    if m < dark:
        exp_s = m / dark
    elif m > bright:
        exp_s = max(0.0, (255.0 - m) / (255.0 - bright))
    else:
        exp_s = 1.0
    return float(min(corner_s, blur_s, exp_s))


class HealthGrid:
    """Persistent map-frame grid of tracking health (EMA of frame scores) and observed-loss penalty."""

    def __init__(self, size_m=60.0, resolution=0.25, origin=(-30.0, -30.0), alpha=0.3,
                 loss_radius=1.0, loss_step=0.5, loss_decay=0.999):
        self.res = float(resolution)
        self.n = int(round(size_m / resolution))
        self.origin = (float(origin[0]), float(origin[1]))
        self.alpha, self.loss_radius = float(alpha), float(loss_radius)
        self.loss_step, self.loss_decay = float(loss_step), float(loss_decay)
        self.health = np.ones((self.n, self.n))
        self.seen = np.zeros((self.n, self.n), bool)
        self.loss = np.zeros((self.n, self.n))

    def _cell(self, x, y):
        i = int(math.floor((y - self.origin[1]) / self.res))
        j = int(math.floor((x - self.origin[0]) / self.res))
        return (i, j) if 0 <= i < self.n and 0 <= j < self.n else None

    def observe(self, x, y, score):
        c = self._cell(x, y)
        if c is None:
            return False
        if not self.seen[c]:
            self.health[c], self.seen[c] = score, True
        else:
            self.health[c] += self.alpha * (score - self.health[c])
        return True

    def mark_loss(self, x, y):
        """Tracking was lost at (x, y): raise the loss penalty of the cells within loss_radius."""
        c = self._cell(x, y)
        if c is None:
            return 0
        r = int(math.ceil(self.loss_radius / self.res))
        i0, i1, j0, j1 = max(0, c[0] - r), min(self.n, c[0] + r + 1), max(0, c[1] - r), min(self.n, c[1] + r + 1)
        ii, jj = np.mgrid[i0:i1, j0:j1]
        near = (ii - c[0]) ** 2 + (jj - c[1]) ** 2 <= r * r
        sub = self.loss[i0:i1, j0:j1]
        sub[near] = np.minimum(1.0, sub[near] + self.loss_step)
        fresh = near & ~self.seen[i0:i1, j0:j1]            # never viewed, but tracking was lost here: start pessimistic
        self.health[i0:i1, j0:j1][fresh] = 0.3
        self.seen[i0:i1, j0:j1] |= near
        return int(near.sum())

    def decay(self):
        self.loss *= self.loss_decay

    def effective(self):
        """Health after the loss penalty; unvisited cells count as healthy."""
        return np.where(self.seen, np.minimum(self.health, 1.0 - self.loss), 1.0)

    def speed_mask(self, min_speed=0.5, threshold=0.7):
        """int8 SpeedFilter values 0..(1-min_speed)*100. Cells healthier than `threshold` run at full speed; the rest
        slow down in proportion to how far below the threshold they are, down to `min_speed`."""
        e = self.effective()
        frac = np.clip((threshold - e) / threshold, 0.0, 1.0)
        out = np.round(frac * (1.0 - min_speed) * 100.0)
        out[~self.seen] = 0
        return out.astype(np.int8)

    def save(self, path):
        np.savez(path, health=self.health, seen=self.seen, loss=self.loss, res=self.res, origin=self.origin)

    def load(self, path):
        d = np.load(path)
        if d['health'].shape != self.health.shape or abs(float(d['res']) - self.res) > 1e-9 \
                or tuple(float(v) for v in d['origin']) != self.origin:
            return False                                   # a grid made for another map layout is not reused
        self.health, self.seen, self.loss = d['health'], d['seen'], d['loss']
        return True


def run_node():
    import rclpy
    from cv_bridge import CvBridge
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool, Float32
    from visualization_msgs.msg import Marker
    from tf2_ros import Buffer, TransformListener

    class VisualHealthMap(Node):
        def __init__(self):
            super().__init__('visual_health_map')
            p = self.declare_parameter
            p('image_topic', '/camera/image_raw')
            p('lost_topic', '/vslam/tracking_lost')
            p('mask_topic', '/gs/speed_filter_mask')
            p('map_frame', 'map')
            p('base_frame', 'base_link')
            p('size_m', 60.0)
            p('resolution', 0.25)
            p('origin_x', -30.0)
            p('origin_y', -30.0)
            p('min_speed', 0.5)
            p('health_threshold', 0.7)
            p('frame_period', 0.5)
            p('publish_period', 2.0)
            p('state_path', '')
            g = self.get_parameter
            self._grid = HealthGrid(g('size_m').value, g('resolution').value, (g('origin_x').value, g('origin_y').value))
            self._path = g('state_path').value
            if self._path and os.path.exists(self._path):
                ok = self._grid.load(self._path)
                self.get_logger().info(f"state {self._path}: {'loaded' if ok else 'ignored (different grid layout)'}")
            self._bridge, self._last_img_t, self._lost_total = CvBridge(), 0.0, 0
            self._tf = Buffer()
            self._tfl = TransformListener(self._tf, self)
            self.create_subscription(Image, g('image_topic').value, self._on_image, qos_profile_sensor_data)
            self.create_subscription(Bool, g('lost_topic').value, self._on_lost, 10)
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._pub = self.create_publisher(OccupancyGrid, g('mask_topic').value, qos)
            self._score_pub = self.create_publisher(Float32, '/vslam/health', 10)
            self._marker_pub = self.create_publisher(Marker, '/vslam/health_marker', 10)
            self._score = 1.0
            self.create_timer(float(g('publish_period').value), self._publish)
            self.get_logger().info(f"visual_health_map: {g('image_topic').value} + {g('lost_topic').value} -> {g('mask_topic').value}")

        def _pose(self):
            try:
                t = self._tf.lookup_transform(self.get_parameter('map_frame').value,
                                              self.get_parameter('base_frame').value, Time())
            except Exception as exc:  # noqa: BLE001 - tf2 raises several exception types
                self.get_logger().warn(f'TF lookup failed: {exc}', throttle_duration_sec=5.0)
                return None
            return t.transform.translation.x, t.transform.translation.y

        def _on_image(self, msg):
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_img_t < float(self.get_parameter('frame_period').value):
                return
            pose = self._pose()
            if pose is None:
                return
            self._last_img_t = now
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            gray = img.mean(axis=2) if img.ndim == 3 else img
            self._score = frame_health(gray)
            self._grid.observe(*pose, self._score)
            self._pose_xy = pose

        def _on_lost(self, msg):
            if not msg.data:
                return
            pose = self._pose()
            if pose is not None:
                self._lost_total += 1
                cells = self._grid.mark_loss(*pose)
                self.get_logger().info(f'tracking lost #{self._lost_total} at ({pose[0]:.1f}, {pose[1]:.1f}): '
                                       f'{cells} cells marked')

        def _publish_indicator(self):
            """Float32 health of the latest frame and a text marker above the robot (RViz: add a Marker display)."""
            self._score_pub.publish(Float32(data=float(self._score)))
            pose = getattr(self, '_pose_xy', None)
            if pose is None:
                return
            m = Marker()
            m.header.frame_id, m.header.stamp = self.get_parameter('map_frame').value, self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = 'vslam_health', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pose[0], pose[1], 1.2
            m.pose.orientation.w, m.scale.z = 1.0, 0.3
            good = self._score >= float(self.get_parameter('health_threshold').value)
            m.color.r, m.color.g, m.color.b, m.color.a = (0.2, 0.8, 0.3, 1.0) if good else (1.0, 0.4, 0.2, 1.0)
            m.text = f'tracking health {self._score:.2f}   lost x{self._lost_total}'
            self._marker_pub.publish(m)

        def _publish(self):
            self._grid.decay()
            grid = OccupancyGrid()
            grid.header.stamp = self.get_clock().now().to_msg()
            grid.header.frame_id = self.get_parameter('map_frame').value
            grid.info.resolution = self._grid.res
            grid.info.width = grid.info.height = self._grid.n
            grid.info.origin.position.x, grid.info.origin.position.y = self._grid.origin
            grid.info.origin.orientation.w = 1.0
            grid.data = self._grid.speed_mask(self.get_parameter('min_speed').value,
                                              self.get_parameter('health_threshold').value).ravel().tolist()
            self._pub.publish(grid)
            self._publish_indicator()
            if self._path:
                self._grid.save(self._path)

    rclpy.init()
    node = VisualHealthMap()
    try:
        try:
            rclpy.spin(node)
        except Exception:  # noqa: BLE001 - a signal can invalidate the context mid-spin
            if rclpy.ok():
                raise
    except KeyboardInterrupt:
        pass
    finally:
        if node._path:
            node._grid.save(node._path)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    run_node()
