#!/usr/bin/env python3
"""Generate worlds/ramp_park.world: three drive-over hills (smooth up-ramp, plateau, down-ramp) with 10/15/20 deg peak grade, walled so
lidar SLAM has structure. Each hill is ONE extruded polyline (no lip at the foot, unlike a tilted box).

  python3 scripts/gen_ramp_world.py > worlds/ramp_park.world
Spawn (-5, 0, 0.3) facing +x. Hills start at x=0, lanes y=-4.2 / 0 / +4.2, 3 m wide.
"""
import math

HILLS = [('hill_6deg', -4.2, 6, 0.5, (0.6, 0.7, 0.6)),
         ('hill_8deg', 0.0, 8, 0.6, (0.7, 0.7, 0.5)),
         ('hill_10deg', 4.2, 10, 0.7, (0.75, 0.5, 0.45))]
PLATEAU, WIDTH = 2.0, 3.0
SLABS = True  # tilted-box slabs; False = one extruded polyline per hill
X0 = 0.0

HEAD = '''<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="ramp_park">
    <physics name='4ms' type='ignored'>
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-contact-system" name="ignition::gazebo::systems::Contact"/>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material>
        </visual>
      </link>
    </model>
'''


def box(name, x, y, z, sx, sy, sz, col=(0.55, 0.55, 0.6)):
    c = ' '.join(map(str, col))
    return f'''    <model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>
      </link></model>
'''


DOWN = 1.5  # descent is 1.5x longer than the climb: the robot's free-rolling front wheels fishtail on a steep down-ramp


def profile(deg, h, n=14):
    """Smoothstep flank z = h(3t^2 - 2t^3): zero slope at foot and crest (the low chassis catches on a knife-edge foot),
    steepest slope 1.5 h / run == tan(deg). Returns (points (x, z), run)."""
    run = 1.5 * h / math.tan(math.radians(deg))
    up = [(run * i / n, h * (3 * (i / n) ** 2 - 2 * (i / n) ** 3)) for i in range(n + 1)]
    down = [(run + PLATEAU + DOWN * (run - x), z) for x, z in reversed(up)]
    return up[:-1] + [(run, h), (run + PLATEAU, h)] + down[1:], run


def hill_slabs(name, yc, deg, h, col):
    """Same S-profile as `hill`, built from thin tilted box slabs (simple convex collision shapes) instead of one extruded
    non-convex polyline whose triangulation we cannot inspect (the robot stalled at the same x on every run)."""
    pts, run = profile(deg, h)
    T = 0.25
    c = ' '.join(map(str, col))
    parts = []
    for k, ((x1, z1), (x2, z2)) in enumerate(zip(pts, pts[1:])):
        L = math.hypot(x2 - x1, z2 - z1)
        ang = math.atan2(z2 - z1, x2 - x1)
        nx, nz = -math.sin(ang), math.cos(ang)  # surface normal (up)
        cx, cz = (x1 + x2) / 2 - nx * T / 2, (z1 + z2) / 2 - nz * T / 2
        L2 = L + 0.02  # tiny overlap so slabs leave no crack
        parts.append(f'''        <collision name="c{k}"><pose>{X0 + cx:.4f} {yc:.3f} {cz:.4f} 0 {-ang:.5f} 0</pose>
          <geometry><box><size>{L2:.4f} {WIDTH} {T}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v{k}"><pose>{X0 + cx:.4f} {yc:.3f} {cz:.4f} 0 {-ang:.5f} 0</pose>
          <geometry><box><size>{L2:.4f} {WIDTH} {T}</size></box></geometry>
          <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>
''')
    return f'''    <model name="{name}"><static>true</static>
      <link name="link">
{''.join(parts)}      </link></model>
''', (1 + DOWN) * run + PLATEAU


def hill(name, yc, deg, h, col):
    # smoothstep flank z = h(3t^2 - 2t^3): zero slope at the foot and crest (the low chassis would catch on a knife-edge
    # foot), steepest slope 1.5 h / run == tan(deg), so `deg` is the true peak grade.
    run = 1.5 * h / math.tan(math.radians(deg))
    N = 14
    up = [(run * i / N, h * (3 * (i / N) ** 2 - 2 * (i / N) ** 3)) for i in range(N + 1)]
    DOWN = 1.5  # descent is 1.5x longer than the climb: the robot's free-rolling front wheels fishtail on a steep down-ramp
    down = [(run + PLATEAU + DOWN * (run - x), z) for x, z in reversed(up)]
    pts = up[:-1] + [(run, h), (run + PLATEAU, h)] + down[1:]
    poly = ''.join(f'<point>{x:.3f} {z:.3f}</point>' for x, z in pts)
    geo = f'<polyline>{poly}<height>{WIDTH}</height></polyline>'
    c = ' '.join(map(str, col))
    return f'''    <model name="{name}"><static>true</static><pose>{X0} {yc + WIDTH / 2:.3f} 0 {math.pi / 2:.5f} 0 0</pose>
      <link name="link">
        <collision name="c"><geometry>{geo}</geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry>{geo}</geometry>
          <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>
      </link></model>
''', (1 + DOWN) * run + PLATEAU


def main():
    out, far = [HEAD], 0
    for n, yc, d, h, col in HILLS:
        s, ln = (hill_slabs if SLABS else hill)(n, yc, d, h, col)
        out.append(s)
        far = max(far, ln)
    x1 = X0 + far + 3
    out.append(box('wall_n', (-8 + x1) / 2, 8.0, 1.0, x1 + 8, 0.2, 2.0))
    out.append(box('wall_s', (-8 + x1) / 2, -8.0, 1.0, x1 + 8, 0.2, 2.0))
    out.append(box('wall_w', -8, 0, 1.0, 0.2, 16, 2.0))
    out.append(box('wall_e', x1, 0, 1.0, 0.2, 16, 2.0))
    # Pillar rows along the drive direction (x) in the gaps between/outside the hills: without them a lidar matcher has
    # nothing to lock onto along x (long uniform hills + distant walls) and the SLAM pose slides.
    k = 0
    for py in (-6.6, -2.1, 2.1, 6.6):
        for px in [-6 + 2.5 * i for i in range(int((x1 + 5) / 2.5))]:
            out.append(box(f'pillar_{k}', round(px, 2), py, 0.8, 0.35, 0.35, 1.6, (0.8, 0.6, 0.3)))
            k += 1
    out.append('  </world>\n</sdf>\n')
    print(''.join(out), end='')


if __name__ == '__main__':
    main()
