<div align="center">

# ROS 2 Autonomous Navigation Stack

### SLAM · Nav2 · Multi-Robot · Frontier Exploration · Fleet Management

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange?logo=gazebo)](https://gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green)](LICENSE)
[![Blog](https://img.shields.io/badge/Blog-Medium-black?logo=medium)](https://medium.com/@darshmenon02/mastering-ros-2-navigation-from-slam-mapping-to-autonomous-obstacle-avoidance-7446e4ff049a)

</div>

---

<details open>
<summary><h2>Contents</h2></summary>

**Get started**
- [1. Install](#1-install) (incl. [Docker](#docker-alternative-to-the-install-above))
- [2. Map · save · navigate](#2-map--save--navigate)

**Navigation & platforms**
- [3. Controllers, SLAM backends & benchmarking](#3-controllers-slam-backends--benchmarking) (incl. [social navigation](#social-navigation-among-pedestrians) · [decentralized multi-robot](#decentralized-every-robot-its-own-goal))
- [4. Platforms — drive bases, chassis skins, how to switch](#4-platforms--drive-bases-chassis-skins-how-to-switch)
- [5. Worlds](#5-worlds)
- [6. Update YAML (tuning)](#6-update-yaml-tuning)

**Multi-robot & fleet**
- [6b. Convoy & swarm formations](#6b-convoy--swarm-formations)
- [7. MAPF · CBF](#7-mapf--cbf)
- [8. Fleet & explore](#8-fleet--explore) (incl. convoy / leader-follower)
- [13. Open-RMF](#13-open-rmf)
- [14. Fleet CLI](#14-fleet-cli)

**Perception, interaction & AI**
- [9. Dynamic obstacles](#9-dynamic-obstacles)
- [10. YOLO object detection](#10-yolo-object-detection)
- [11. ArUco docking](#11-aruco-docking)
- [12. LLM voice navigation](#12-llm-voice-navigation)
- [15. Gaussian Splatting capture](#15-gaussian-splatting-capture)
- [16. AI training (YOLO · Gaussian Splat keepout · RL)](#16-ai-training-yolo--gaussian-splat-keepout--rl)

**Reference**
- [Standalone tools](#standalone-tools)
- [17. Fixes](#17-fixes)

</details>

---

## 1. Install

One launch → Gazebo + SLAM/Nav2 + RViz. Scale to a fleet with one arg. Humble/Jazzy params auto-selected from `$ROS_DISTRO`.

Deep dive → [`concepts.md`](concepts.md) · launch args → `ros2 launch rosnav_bot <file> --show-args`

```bash
# Ubuntu 22.04 / Humble — use jazzy on 24.04
sudo apt install -y \
  ros-humble-ros-gz ros-humble-ros-gz-bridge \
  ros-humble-xacro ros-humble-joint-state-publisher \
  ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-teleop-twist-keyboard \
  ros-humble-laser-filters ros-humble-rviz2
# optional SLAM backends:
#   sudo apt install ros-humble-rtabmap-ros ros-humble-cartographer-ros

git clone https://github.com/darshmenon/rosnav.git ~/rosnav
cd ~/rosnav && colcon build --symlink-install
source /opt/ros/humble/setup.bash && source install/setup.bash
```

### Docker (alternative to the install above)

```bash
xhost +local:root   # allow container GUI (Gazebo/RViz) to reach the host X server
docker compose up --build rosnav
# inside the container:
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true
```

### Standalone tools

Small tools that work on any Nav2 robot, not only this one.

| Tool | Answers |
|---|---|
| [nav2_doctor](https://github.com/darshmenon/nav2_doctor) | Why isn't my robot moving? |
| [nav2_fault_inject](https://github.com/darshmenon/nav2_fault_inject) | Does my stack recover from faults? |
| [nav_explore_eval](https://github.com/darshmenon/nav_explore_eval) | How good was that exploration run? |

```bash
# source ROS 2 first
pip install nav2_doctor nav2_fault_inject nav_explore_eval
nav2_doctor --once 10      # watch 10 s, then name a likely cause
```


---

## 2. Map · save · navigate

### A — Drive with teleop (build the map)

```bash
# Terminal 1 — SLAM only (no frontier). Keep safety:=true so /cmd_vel reaches Gazebo.
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital

# Terminal 2 — keyboard drive
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keys: `i` forward · `,` back · `j`/`l` turn · `k` stop · `q`/`z` speed.  
Watch the map in RViz (`Map` on `/map`), or:

```bash
ros2 topic hz /scan          # ~10 Hz
ros2 topic hz /odom          # ~50 Hz
ros2 topic echo /map --once --field info    # width/height should grow
# Optional: watch / reject malformed scans (on by default in slam_nav via scan_gate:=true)
ros2 run rosnav_bot scan_quality_gate.py --ros-args -p use_sim_time:=true
```

Or let the robot explore alone: add `explore:=true` to the launch above.

**Frontier exploration:** with `explore:=true` the robot drives to the edge between mapped and unknown space (a *frontier*), maps what it finds, and repeats until none are left. Three worlds mapped, 30 s per frame:

**Multi-robot allocation (offline, synthetic):** with the coordinator's own `utility` scorer on random scenarios, `allocation:=hungarian` cut assigned travel distance by 3.8% to 36.8% against greedy for about the same frontier size, with no duplicate goals. Not a robot run ([details](concepts.md#hungarian-vs-greedy-offline-benchmark-2026-11-23)).

`ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true controller:=rpp explorer:=frontier`

| Hospital | House | Simple rooms |
|:---:|:---:|:---:|
| <img src="images/frontier_maps/hospital.gif" width="260"> | <img src="images/frontier_maps/house.gif" width="200"> | <img src="images/frontier_maps/simple_rooms.gif" width="240"> |
| 133.1k cells · 3.4 cm | 47.0k cells · 12.7 cm | 98.3k cells · 3.7 cm |

Ready-made maps: `src/rosnav_bot/maps/map_{cafe,hospital,house,simple_rooms}.yaml` (+ [RTAB-Map 3D views](#rtab-map-visual-slam-rgb-d-cafe)) — skip exploring and [navigate on them directly](#c--navigate-on-the-saved-map).

Exploration backend defaults to `builtin` (best result in the 2026-10-11 cafe test — see
`concepts.md` §9 for the earlier comparison). Switch it with `explorer:=`:

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true explorer:=builtin
# explorer:=builtin (default) | explore_lite | frontier | rrt
```

How `explorer:=builtin` picks a goal, step by step: [frontier exploration pipeline](concepts.md#9-frontier-exploration)
(frontier mask → reachability filter → clustering → safe goal placement → utility scoring).

`explorer:=builtin` extras (`concepts.md` §9 for details):
- `exploration_boundary:="x1,y1,x2,y2,..."` — confine frontiers to a map-frame polygon
- `resume_session:=true` — continue from the last visited-frontier checkpoint
  (`<map_prefix>_session.json`, written automatically every 10 goals) instead of starting fresh
- `info_gain_mode:=fov` (with `frontier_scorer:=weighted`) — sensor-cone info gain instead of
  the default fixed-radius `ring`; tune with `info_gain_fov`/`info_gain_max_depth`

### B — Save the map

```bash
ros2 run nav2_map_server map_saver_cli -f src/rosnav_bot/maps/map_hospital
```

Writes `map_hospital.yaml` + `map_hospital.pgm`. Then `Ctrl+C` the SLAM launch.  
(With `explore:=true`, maps autosave to `~/.ros/rosnav_maps/map_<world>.*`; copy into `src/rosnav_bot/maps/` to keep one.)

### C — Navigate on the saved map

```bash
ros2 launch rosnav_bot robot.launch.py world_name:=hospital \
  map:=src/rosnav_bot/maps/map_hospital.yaml
```

AMCL localizes on the static map — no more SLAM. Send a goal:

**RViz**  
1. Fixed Frame = `map`  
2. **2D Pose Estimate** — seed AMCL if particles are wide  
3. **2D Goal Pose** — click+drag the goal  

**CLI**
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: -1.0}, orientation: {w: 1.0}}}}"

ros2 run rosnav_bot fleet_manager.py goto '' 2.0 -1.0    # single robot
ros2 run rosnav_bot fleet_manager.py goto robot1 room_a  # named location
```

Goal accepted but no motion? Keep `safety:=true` (Nav2 `/cmd_vel` → Gazebo `/cmd_vel_safe`).

Multi-robot explore runs also autosave to `~/.ros/rosnav_maps/`. Multi-SLAM (`slam_mode:=multi`): save `/map_merged` with `-t /map_merged` or `fleet_manager.py savemap`.

<p align="center">
  <img src="images/nav2_hospital_prebuilt_map.gif" alt="Nav2 autonomous navigation on the prebuilt hospital map" width="720"/>
  <br/><sub>Nav2 patrol on the prebuilt hospital map (<code>slam:=false controller:=rpp</code>) · green = global plan</sub>
</p>

| Swap | Corridor (1.5 m) | Pedestrian hall |
|:---:|:---:|:---:|
| <img src="images/decentral_gz/swap_4.gif" alt="4 robots swapping places in Gazebo with Nav2" width="240"> | <img src="images/decentral_gz/corridor_4.gif" alt="4 robots interchanging through a 1.5 m corridor in Gazebo with Nav2" width="330"> | <img src="images/decentral_gz/crowd_4.gif" alt="4 robots crossing a pedestrian hall in Gazebo with Nav2" width="250"> |
| 4 robots swap places | 4 robots interchange | 4 robots cross a hall of walkers |

<sub>Live in Gazebo + Nav2 (`controller:=decentral decentral_ctrl:=vo`, 3x speed) · all goals reached, 0 robot collisions · [original corridor video (real speed)](images/decentral_gz/corridor_4.mp4)</sub>

<p align="center">
  <img src="images/decentral_gz/swap4_vo_vs_mppi_prior.gif" alt="4 robots swapping places in Gazebo: vo (left) vs mppi_prior (right)" width="560"/>
  <br/><sub>Same 4-robot swap, two controllers: sampled velocity obstacle (<code>vo</code>, left) vs MPPI with a velocity-obstacle prior + yield rule (<code>mppi_prior</code>, right)</sub>
</p>

---

## 3. Controllers, SLAM backends & benchmarking

### Controllers & sensors (orthogonal)

```bash
# MPPI or RPP instead of DWB (Humble; Jazzy already defaults to MPPI). Ackermann always MPPI.
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital controller:=mppi explore:=true
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital controller:=rpp explore:=true

# UKF instead of EKF for the wheel-odom+IMU fusion filter (odom->base_link TF)
ros2 launch rosnav_bot slam_nav.launch.py localization_filter:=ukf explore:=true

# slam_toolbox run mode (slam_algo:=2d only): online_async (default) | online_sync | lifelong
ros2 launch rosnav_bot slam_nav.launch.py slam_toolbox_mode:=online_sync explore:=true

# 3D lidar / RTAB-Map (diff only)
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=3d explore:=true

# More SLAM backends (same Nav2 stack)
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=cartographer explore:=true   # needs cartographer-ros
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=vslam world_name:=cafe explore:=true
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=multisensor explore:=true    # RGB-D + lidar
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=multisensor explore:=true

# ORB-SLAM3 (feature-based VSLAM — tracker runs in a separate Docker/bare-metal
# process, see docker/orb_slam3/README.md and concepts.md §3)
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=orbslam3 world_name:=cafe explore:=true
docker compose up orb_slam3    # separate terminal
```

**All SLAM backends in this repo**, at a glance (full comparison → `concepts.md` §3):

| `slam_algo:=` | Package | Sensors | Native / sidecar |
|---|---|---|---|
| `2d` (default) | slam_toolbox | 2D lidar | Native (apt) |
| `cartographer` | Cartographer | 2D lidar + IMU | Native (apt) |
| `3d` | RTAB-Map | 3D lidar + RGB | Native (apt) |
| `vslam` | RTAB-Map | RGB-D | Native (apt) |
| `multisensor` | RTAB-Map | RGB-D + lidar | Native (apt) |
| `cslam` | Swarm-SLAM | 3D lidar (fleet) | Native (`link_third_party.sh --cslam`) |
| `orbslam3` | ORB-SLAM3 | RGB-D | Tracker: Docker sidecar / bare-metal (`docker/orb_slam3/`); grid: native bridge node |

In RViz (`slam_explore.rviz`): "Local Plan" shows whichever controller's selected
path; enable "MPPI Candidate Trajectories" (off by default) when `controller:=mppi`
to see the sampled velocity rollouts it's scoring; "SLAM Pose Graph" shows
slam_toolbox's nodes + loop-closure constraints live; "Fused Odom (EKF/UKF)" vs
"Wheel Odom (raw)" (off by default) lets you watch the localization filter correct
drift, with its position-covariance ellipse on.

Route Server lanes (cafe): `route_graph:=auto`; make a graph for any map with `scripts/map_to_route_graph.py` (see concepts.md).

### Social navigation among pedestrians

![social navigation demo](assets/social_nav/nav_showcase.gif)

Own `RiskPlanner` (not Nav2's controller) with learned, conformal-uncertain pedestrian prediction. Offline, 10 seeds, 16 pedestrians (rerun after the `sigma_scale` fix): 10% collisions vs 100% for a reactive planner, both 70% success. In Nav2 the same predictions only shape the costmap (`dynobs_pipeline:=external`); `controller:=` still drives. Details: `concepts.md` §47.

#### Benchmark and adversarial crowds

Reactive vs predictive vs risk planners, 15 seeds, 4–24 pedestrians: the risk planner collides least, but reaches no goal at 16 or 24 pedestrians within 25 s; given 60 s it reaches the goal in 83% of 30 fresh seeds at 24 pedestrians (23% collide), so the 25 s limit, not a frozen planner, was the cause. Run `python3 src/rosnav_bot/scripts/social_nav_adversary.py --bench` (tables in `images/social_nav_adversary/`, details in [concepts.md](concepts.md)).

### Decentralized: every robot, its own goal

| Swap (8 robots) | Corridor (1.5 m wide) | Crowd (pedestrians) |
|:---:|:---:|:---:|
| <img src="images/decentral_nav/swap_mppi_prior.gif" width="250"> | <img src="images/decentral_nav/corridor_mppi_prior.gif" width="250"> | <img src="images/decentral_nav/crowd_vo.gif" width="250"> |
| `mppi_prior` · 15.7 s · 0 collisions | `mppi_prior` · 38.9 s · 0 collisions | `vo` · 24.0 s · 0 collisions |

*8 robots swapping places (`mppi_prior`), passing through a 1.5 m corridor (`mppi_prior`), and crossing a pedestrian hall (`vo`); trails = recent path, stars = goals, orange rings = pedestrian personal space. No central planner: sampled velocity obstacle (`vo`) and MPPI with a velocity-obstacle prior + yield rule (`mppi_prior`) beat plain goal-seeking, which collides 19 times per run in the swap. Centralized PP/ECBS stays more reliable on random grids. Run: `python3 src/rosnav_bot/scripts/decentral_nav_sim.py bench` — tables and details in [concepts.md](concepts.md).*

---

Each robot keeps its Nav2 planner and goal (`navigate_to_pose`); `decentral_nav_node.py` replaces only the local controller: it follows the robot's `/plan`, reads the neighbours' `/odom`, and publishes `cmd_vel_nav` (diff-drive, same slot the MPC controller uses).

```bash
ros2 launch rosnav_bot multi_robot.launch.py world_name:=cafe robot_count:=4 explore:=false rviz:=true \
    controller:=decentral decentral_ctrl:=vo          # or decentral_ctrl:=mppi_prior
# give each robot its own goal:
ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 3.0, y: 1.0}}}}"
ros2 action send_goal /robot2/navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: -3.0, y: -1.0}}}}"
```

*Status: experimental. Live in Gazebo + Nav2 with `vo`: 4-robot swap, 4-robot 1.5 m corridor interchange and a 4-robot pedestrian hall all reached every goal with 0 robot collisions; `mppi_prior` is not reliable live yet (corridor 1/2) and 8 robots did not boot under load — details in [concepts.md](concepts.md).*

### SLAM in RViz

#### Collaborative SLAM (2 robots, map merging, cafe)

```bash
ros2 launch rosnav_bot multi_robot_multi_slam.launch.py world:=cafe robot_count:=2
```

Per-robot slam_toolbox maps merged into `/map_merged` (10x speed).

| Two-robot C-SLAM map merging | 3-robot fleet exploration (cafe, closed) |
|:--:|:--:|
| <img src="images/cslam_map_merging_cafe.gif" alt="Two-robot C-SLAM map merging in RViz" width="420"> | <img src="images/fleet_cafe_exploration.gif" alt="3 robots exploring the cafe until no frontiers are left" width="300"> |

#### RTAB-Map 3D lidar

`ros2 launch rosnav_bot slam_nav.launch.py world_name:=simple_rooms lidar_type:=3d slam_algo:=3d explore:=true`

![RTAB-Map 3D lidar exploring simple_rooms in RViz](images/rtabmap_3d_lidar_simple_rooms.gif)

#### slam_toolbox + MPC controller (maze)

`controller:=mpc world_name:=maze explore:=true`

#### RTAB-Map visual SLAM (RGB-D, cafe)

`slam_algo:=vslam world_name:=cafe` (`vslam.rviz`)

| Exploring the cafe (RViz) | 3D cloud (RViz) | 3D cloud (MeshLab) |
|:---:|:---:|:---:|
| <img src="images/rtabmap_visual_cafe.gif" alt="RTAB-Map RGB-D visual SLAM exploring the cafe in RViz" width="300"> | <img src="images/rtabmap/cafe_3d_cloud.png" width="260"> | <img src="images/rtabmap/cafe_3d_meshlab.png" width="260"> |
| RTAB-Map RGB-D visual SLAM | 682k coloured points | `rtabmap-export --cloud` |

#### ORB-SLAM3 (sidecar, cafe)

Needs GTK-enabled OpenCV for the viewer windows, see `docker/orb_slam3/params/rosnav_rgbd_ros_params.yaml`.

<table align="center">
  <tr>
    <td align="center"><b>Full system live</b> (Gazebo, RViz, Map Viewer, Current Frame)</td>
    <td align="center"><b>Map Viewer, cafe</b></td>
  </tr>
  <tr>
    <td><img src="images/orbslam3_full_demo_2.png" alt="Full system live: Gazebo, RViz, ORB-SLAM3 Map Viewer and Current Frame" width="420"/></td>
    <td><img src="images/orbslam3_cafe_map_viewer.png" alt="ORB-SLAM3 Map Viewer, cafe" width="420"/></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><b>Current Frame, tracked features (cafe)</b><br><img src="images/orbslam3_cafe_current_frame.png" alt="ORB-SLAM3 tracked features, cafe" width="420"/></td>
  </tr>
</table>

### PID vs LQR vs MPC tracking (offline)

Same three paths, 10 runs each, ideal unicycle, no ROS. `pid_goal` is `pid_controller.py` as shipped (aims at the final goal, so it cuts corners); `pid_carrot` is the same law aimed at a point 0.5 m ahead on the path. All reached the goal in 10/10 runs. The earlier LQR ran above its `v_ref` (it counted its lookahead lead as error, so it looked fastest); it now cruises at `v_ref`, and with `q_cross` 20 / lookahead 0.15 / `v_ref` 0.42 (tuned on seeds 10-19, scored on 0-9) it tracks curves close to MPC (0.022 vs 0.018 m mean error on the S-curve, 0.023 vs 0.027 m on the tight turn) at MPC-like speed (20.5 vs 20.1 s, 14.0 vs 14.4 s). Ideal unicycle only: no noise or actuator lag, so a real robot may need a lower `v_ref`. The MPC acceleration limit was applied per 0.2 s prediction step to a command that lasts one 0.1 s control period, so it was effectively 2x `a_max`; it now uses the control period for the first command. Full table and method: [`docs/tracker_comparison.md`](docs/tracker_comparison.md), rerun with `src/rosnav_bot/scripts/compare_trackers.py`.

| Path | Controller | XTE mean (m) | XTE max after 3 s (m) | Time to goal (s) | Max dv per step (m/s) | Solve median / p95 (ms) |
|---|---|---|---|---|---|---|
| straight | pid_goal | 0.047 | 0.157 | 13.3 | 0.46 | 0.01 / 0.01 |
| straight | pid_carrot | 0.009 | 0.033 | 20.4 | 0.28 | 0.03 / 0.06 |
| straight | lqr | 0.010 | 0.022 | 15.2 | 0.10 | 0.21 / 1.29 |
| straight | mpc | 0.015 | 0.063 | 17.1 | 0.10 | 2.79 / 4.88 |
| s_curve | pid_goal | 0.401 | 0.852 | 14.1 | 0.09 | 0.00 / 0.00 |
| s_curve | pid_carrot | 0.032 | 0.056 | 25.6 | 0.30 | 0.03 / 0.04 |
| s_curve | lqr | 0.022 | 0.040 | 20.5 | 0.10 | 0.18 / 1.14 |
| s_curve | mpc | 0.018 | 0.072 | 20.1 | 0.10 | 3.37 / 5.84 |
| tight_turn | pid_goal | 0.539 | 1.243 | 9.4 | 0.23 | 0.00 / 0.01 |
| tight_turn | pid_carrot | 0.033 | 0.133 | 18.5 | 0.28 | 0.02 / 0.03 |
| tight_turn | lqr | 0.023 | 0.067 | 14.0 | 0.10 | 0.14 / 0.84 |
| tight_turn | mpc | 0.027 | 0.063 | 14.4 | 0.10 | 2.90 / 4.66 |

### Benchmarks

**Controller / localization-filter / SLAM-mode:** `benchmark.py mode:=nav|accuracy|slam` + `mode:=report` compares any of the
above numerically and writes a self-contained HTML dashboard. Local chart
generation is available from the reporting scripts but is intentionally kept
out of this README — see concepts.md §3/§6b/§7 for the full run/compare
walkthrough (controller: dwb/mppi/rpp via `mode:=nav`; EKF/UKF via
`mode:=accuracy`; slam_toolbox_mode via `mode:=slam`).

**SLAM backends (headless compare)**

```bash
# Default matrix: 2d | cartographer | vslam | multisensor | 3d  (maze, 120s explore)
./src/rosnav_bot/scripts/benchmark_slam.sh
WORLD=hospital DURATION_S=90 ALGOS="2d cartographer multisensor" ./src/rosnav_bot/scripts/benchmark_slam.sh
# → /tmp/rosnav_slam_bench/<stamp>/comparison.md (+ per-algo summary.json / map.*)
```

Install Cartographer once if you want that row:
`sudo apt install ros-${ROS_DISTRO}-cartographer-ros`

**Headless smoke (all AMRs map + move)**

```bash
# Gazebo server only — no GUI. Checks /odom /scan /map and a short drive per platform.
./src/rosnav_bot/scripts/smoke_amr_matrix.sh
# optional filters:
#   WORLD=maze BOOT_WAIT_S=50 ./src/rosnav_bot/scripts/smoke_amr_matrix.sh
#   ONLY=ackermann,diff_husky ./src/rosnav_bot/scripts/smoke_amr_matrix.sh
```

Stop other Gazebo/ROS sims first — parallel `gz sim` instances starve DDS and make later variants fail.

---

## 4. Platforms — drive bases, chassis skins, how to switch

Two independent launch args:

| Arg | What it changes | Values |
|---|---|---|
| `drive_type` | Physics + Gazebo plugin + Nav2 params (how it moves) | `diff` (default) · `mecanum` · `ackermann` |
| `robot_model` | Chassis **visual** only (same footprint / wheels / Nav2) | `custom` (default) · `mir100` · `husky` |

`mir100` / `husky` only work with `drive_type:=diff`. Mixing them with mecanum/ackermann is ignored (with a warning).

| Platform | Launch knobs | Motion | Notes |
|---|---|---|---|
| Diff box (default) | `drive_type:=diff` | Forward + turn in place | DWB (Humble, default) · MPPI (`controller:=mppi`) · RPP (`controller:=rpp`) |
| Mecanum | `drive_type:=mecanum` | Holonomic — can strafe (`vy`) | Nav2 unlocks `max_vel_y`; no pre-rotate |
| Ackermann (car-like) | `drive_type:=ackermann` | Front steer, min turning radius ~0.66 m | Always MPPI; keep `safety:=true` |
| MiR100 look | `robot_model:=mir100` (+ diff) | Same as diff | Mesh skin only |
| Husky look | `robot_model:=husky` (+ diff) | Same as diff | Mesh skin only |

### Switch (single robot — map + navigate)

```bash
# Diff (default)
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=diff explore:=true

# Holonomic
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=mecanum explore:=true

# Car-like
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=ackermann explore:=true safety:=true

# Same drive, different look
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital robot_model:=mir100
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital robot_model:=husky

# Navigate on a saved map (same args work on robot.launch.py)
ros2 launch rosnav_bot robot.launch.py world_name:=hospital \
  map:=src/rosnav_bot/maps/map_hospital.yaml drive_type:=ackermann safety:=true
```

### Drive examples (mecanum / ackermann)

Strafe (mecanum):
```bash
ros2 topic pub -r 20 /cmd_vel_safe geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.3, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

Ackermann steer-while-driving:
```bash
ros2 topic pub -r 20 /cmd_vel_safe geometry_msgs/msg/Twist \
  "{linear: {x: 0.4, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.3}}"
```

Deep dive → [concepts.md §18–20](concepts.md#18-mecanum-holonomic-drive) (mecanum / ackermann / MiR100 / Husky).

### Switch (fleet)

```bash
ros2 launch rosnav_bot multi_robot.launch.py drive_type:=mecanum
ros2 launch rosnav_bot multi_robot.launch.py drive_type:=ackermann
ros2 launch rosnav_bot multi_robot.launch.py robot_model:=mir100
ros2 launch rosnav_bot multi_robot.launch.py robot_model:=husky
```

---

## 5. Worlds

| | |
|---|---|
| Indoor | `hospital` `house` `office` `warehouse` `maze` `corridor` `obstacles` |
| Special | `empty` · `warehouse_depot` (`scripts/download_depot_model.sh` if needed) |
| Terrain-friction benchmark | `multi_terrain_robot_diff` — 4 zones (concrete/asphalt/gravel/low-friction tile), see §36-37 in concepts.md |
| Coverage sanity target | `coverage_100` — single bounded 11m x 9m room, no internal walls/furniture; see coverage-plateau finding below |
| No map yet | `outdoor` `multi_terrain` — use `explore:=true` |

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=warehouse explore:=true
ros2 launch rosnav_bot multi_robot.launch.py world:=house
```

**Terrain-aware speed costmap** (§36-37) — the robot's 2D lidar has no terrain semantics, so this slows it down via a Nav2 SpeedFilter mask instead, either baked from the world's SDF friction values or driven live from the RGB-D camera:

```bash
# Static, ground-truth mask baked from the world file's <mu> friction values:
ros2 run rosnav_bot gen_terrain_speed_mask.py \
    --world src/rosnav_bot/worlds/multi_terrain_robot_diff.world \
    --align-to src/rosnav_bot/maps/map_multi_terrain_robot_diff.yaml \
    --out src/rosnav_bot/maps/terrain_speed_multi_terrain_robot_diff.yaml
ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff explore:=true \
    gs_speed_mask:=src/rosnav_bot/maps/terrain_speed_multi_terrain_robot_diff.yaml

# Live, camera-driven mask (heuristic depth-roughness proxy — no static file needed):
ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff explore:=true \
    terrain_live_camera:=true
```

**Known finding — `explore_lite` coverage plateau on a large open room:** on `coverage_100`
(single bounded room, no internal walls), `explore_lite` reliably plateaus around
55-60% map coverage and stops making progress well before the room is fully mapped,
even though a large contiguous unknown region remains inside the walls with a clear
free/unknown frontier boundary around it. Screenshots below are from the final stages
of exploration, with the robot near one local frontier cluster instead of the large
remaining region:

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=coverage_100 explore:=true
```

<table align="center">
  <tr>
    <td align="center"><b>Initial — just the first scan sweep</b></td>
    <td align="center"><b>Full room — large gray region still unknown</b></td>
    <td align="center"><b>Close-up — final stage of exploration</b></td>
  </tr>
  <tr>
    <td><img src="images/coverage_100_explore_plateau_initial.png" alt="explore_lite on coverage_100, initial state right after the first scan sweep" width="220"/></td>
    <td><img src="images/coverage_100_explore_plateau_overview.png" alt="explore_lite coverage plateau on coverage_100, full room view" width="220"/></td>
    <td><img src="images/coverage_100_explore_plateau_closeup.png" alt="explore_lite coverage plateau on coverage_100, close-up on the stuck robot" width="220"/></td>
  </tr>
</table>

`explorer:=builtin` (`frontier_coordinator.py`/`frontier_explorer.py`) does no better on
this world — it stops even earlier (~10% coverage), logging every candidate frontier as
`unreachable`/`failed`. Not yet root-caused; tracked as an open issue rather than tuned
around.

---

## 6. Update YAML (tuning)

All configs live under `src/rosnav_bot/config/`. With `--symlink-install`, edit then **relaunch** (no rebuild).

| Want to change… | Edit |
|---|---|
| Named places (`room_a`, `goto`) | `locations.yaml` |
| ArUco dock ID / staging / stand-off | `docks.yaml` |
| Nav2 speeds, footprint, costmaps (diff, Humble) | `nav2_params.yaml` |
| Same on Jazzy | `nav2_params_jazzy.yaml` |
| MPPI / mecanum / ackermann | `nav2_params_mppi.yaml` · `nav2_params_mecanum.yaml` · `nav2_params_ackermann.yaml` |
| Multi-robot Nav2 | `nav2_multirobot_params.yaml` (+ `_jazzy`) |
| SLAM Toolbox | `mapper_params_online_async.yaml` · `mapper_params_per_robot.yaml` |
| RMF lanes / fleet policy | `rmf_fleet.yaml` |
| Keep-out zones | `no_go_zones.yaml` |

```bash
# locations.yaml — then: ros2 run rosnav_bot fleet_manager.py goto '' kitchen
#   kitchen: {x: 3.0, y: -1.5, yaw: 0.0}

# nav2_params.yaml — raise speed:
#   controller_server → FollowPath → max_vel_x: 0.5

source install/setup.bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true
```

Maps: `src/rosnav_bot/maps/map_<world>.yaml` (+ `.pgm`) · use `map:=...` on launch.  
More → [`concepts.md`](concepts.md).

---

## 6b. Convoy & swarm formations

```bash
ros2 launch rosnav_bot multi_robot.launch.py world_name:=arena_square robot_count:=3 explore:=false \
  prebuilt_localization:=static follow:=true follow_spacing:=1.0
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel   # drive the leader
ros2 param set /leader_follower formation wedge   # column | line | wedge | diamond | echelon | circle — live, slots glide
```

![Leader-follower convoy cycling column, wedge, line, diamond, circle, echelon in RViz](images/convoy_leader_follower.gif)

<sub>`rviz/convoy.rviz` · gap held at 1.06 m ±0.07 in column mode · gap speed-adaptive · next robot takes over if the leader dies · details → [`concepts.md` §43](concepts.md)</sub>

| Gazebo, 5 robots | Simulation, 5 robots | Robot 1 dies at 25 s |
|---|---|---|
| ![Five robots forming a wedge leaderless in Gazebo](images/decentral_gz/swarm_5_wedge.gif) | ![Leaderless wedge of 5 robots in a matplotlib sim](images/swarm_formation/anim_run.gif) | ![Leaderless vs leader-based when robot 1 dies at 25 s](images/swarm_formation/leader_vs_leaderless.png) |

| | |
|---|---|
| Launch | `controller:=decentral decentral_swarm:=wedge` (also `line`, `diamond`, `column`, `circle`) |
| Idea | No leader: every robot derives its own slot from the others |
| Gazebo, 5 robots | Closest pair 0.94 m, no collisions, slot error 0.59 m (machine under load; clean re-record pending) |
| Simulation, 3-12 robots | All settle, final slot error about 0.01-0.02 m |
| Details | [`concepts.md` §49](concepts.md) |

---

## 7. MAPF · CBF

<p align="center"><img src="images/mapf/gazebo_16robots.gif" alt="16 diff-drive robots following a CBS/ECBS plan on a Gazebo grid" width="460"/></p>

```bash
python3 src/rosnav_bot/scripts/mapf_compare.py                         # independent vs PP vs CBS vs ECBS → images/mapf/
ros2 launch rosnav_bot mapf_gazebo.launch.py                           # 16 robots, ECBS plan, Gazebo grid world
ros2 launch rosnav_bot mapf_gazebo.launch.py algo:=cbs agents:=12 seed:=3
ros2 launch rosnav_bot mapf_gazebo.launch.py nav:=true agents:=1       # Nav2 (A* NavFn + RPP) on the grid map, robot1 only
ros2 run rosnav_bot cbf_safety_filter.py --ros-args -p self_ns:=robot1 -p neighbors:="['robot2']" \
    -r cmd_vel_in:=/robot1/cmd_vel_nav -r cmd_vel_out:=/robot1/cmd_vel  # control-barrier-function filter (not in launch files yet)
```

<p><sub>MAPF = offline conflict-free plan for all robots (CBS optimal, ECBS bounded, PP fast); CBF = runtime filter that keeps robots ≥ safe_dist apart — details in concepts.md</sub></p>

## 8. Fleet & explore

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true
ros2 launch rosnav_bot multi_robot.launch.py robot_count:=2
ros2 launch rosnav_bot multi_robot.launch.py fleet_mgmt:=true
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi      # → /map_merged, drift-corrected via collab_loop_closure
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi collab_loop_closure:=false  # static known-pose merge only
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi lidar_type:=3d slam_algo:=3d rviz:=true  # RTAB-Map 3D SLAM, view cloud_map in RViz
ros2 launch rosnav_bot multi_robot.launch.py merge_scans:=true     # → /map_fused

# Convoy: robot2..N trail robot1 along its path (gap widens with speed; next robot takes over if the leader dies)
ros2 launch rosnav_bot multi_robot.launch.py robot_count:=3 explore:=false follow:=true follow_spacing:=1.0
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel   # drive the leader

ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital safety:=true
ros2 run rosnav_bot mission_server.py patrol robot1 1,2,0 3,4,90
ros2 run rosnav_bot coverage_planner.py
```

---

## 9. Dynamic obstacles

Spawn a patrolling obstacle to test avoidance and [`obstacle_tracker.py`](concepts.md#25-moving-obstacle-tracking-obstacle_trackerpy) against a moving object, not just static walls.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=maze dynamic_obstacles:=1
ros2 launch rosnav_bot multi_robot.launch.py dynamic_obstacles:=2 dynamic_obstacle_axis:=x_axis

ros2 run rosnav_bot obstacle_tracker.py    # watch it get tracked
```

Details → [concepts.md §26](concepts.md#26-dynamic-obstacles-dynamic_obstacle_driverpy).

---

## 10. YOLO object detection

Needs: `pip install ultralytics`. Camera is enabled automatically with `enable_yolo:=true`.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=warehouse enable_yolo:=true

# Tune
ros2 launch rosnav_bot slam_nav.launch.py world_name:=warehouse enable_yolo:=true \
  yolo_model:=yolov8n.pt yolo_confidence:=0.6 yolo_classes:=person,chair
```

Topics: `yolo/detections` · `yolo/image_annotated`

Stock `yolov8n.pt` (COCO) detects nothing in stylized sim worlds like `cafe` — fine-tune on collected sim frames:

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe enable_rgbd:=true explore:=true
# auto-labeled (no manual annotation) for cafe's 5 known table poses:
ros2 run rosnav_bot yolo_collect.py --ros-args \
  -p out_dir:=$HOME/yolo_data/cafe_auto -p classes:=table -p map_frame:=odom \
  -p auto_label_config:=$(pwd)/src/rosnav_bot/config/yolo_auto_label_cafe.yaml \
  -p max_frames:=200 -p use_sim_time:=true
python3 src/rosnav_bot/scripts/yolo_train.py --data $HOME/yolo_data/cafe_auto/dataset.yaml --epochs 50
```

Details (why `map_frame:=odom`, not the default `map`) → [concepts.md §35-A](concepts.md#35-ai-training-pipelines-yolo--gs-keepout--rl).

---

## 11. ArUco docking

Needs: `enable_camera:=true` and `sudo apt install ros-humble-cv-bridge python3-opencv`. Hospital world has the dock marker.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital enable_camera:=true rviz:=true

ros2 run rosnav_bot fleet_manager.py dock '' charging_dock
ros2 run rosnav_bot fleet_manager.py undock '' 0.5 0.05

# Visual approach only (skip Nav2 staging)
ros2 run rosnav_bot aruco_dock.py --ros-args -p dock_name:=charging_dock
```

Dock poses / marker IDs → `config/docks.yaml`. Live view: `/tmp/aruco_dock_view.jpg` or RViz `Image` on `/camera/image_raw`.


---

## 12. LLM voice navigation

Needs: `ollama serve` and a pulled model (`ollama pull llama3.1`). Start the nav stack first. `station_server.py` exposes dock/undock/status as ROS 2 actions so the planner can chain them.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital enable_camera:=true

ros2 run rosnav_bot station_server.py
ros2 run rosnav_bot llm_nav.py
# type or speak: go to room_b · stop
# multi-step: undock, go to room_b, then come back and dock

# Text only (no mic)
ros2 topic pub /llm_nav/command std_msgs/msg/String \
  "data: 'undock, go to room_b, then come back and dock'" --once
```

Named places → `config/locations.yaml`. Docks → `config/docks.yaml`. Replies also publish on `/llm_nav/reply`.

Manual station actions (no LLM):

```bash
ros2 service call /get_robot_status rosnav_bot/srv/GetRobotStatus
ros2 action send_goal /dock_to_station rosnav_bot/action/DockToStation "{station: charging_dock}"
ros2 action send_goal /undock_from_station rosnav_bot/action/UndockFromStation "{}"
```

---

## 13. Open-RMF

```bash
ros2 launch rosnav_bot multi_robot.launch.py explore:=false robot_count:=2
ros2 launch rosnav_bot rmf_fleet.launch.py robot_count:=2 docking:=noop
ros2 run rosnav_bot rmf_submit_task.py patrol room_a room_b --rounds 2
```

Details → [concepts.md §11b](concepts.md#11b-open-rmf-traffic-scheduling-experimental).

---

## 14. Fleet CLI

```bash
ros2 run rosnav_bot fleet_manager.py list|status|health
ros2 run rosnav_bot fleet_manager.py goto robot1 room_a
ros2 run rosnav_bot fleet_manager.py teleop robot1
ros2 run rosnav_bot fleet_manager.py savemap src/rosnav_bot/maps/map_hospital
ros2 run rosnav_bot fleet_manager.py mission robot1 patrol room_a room_b
ros2 run rosnav_bot fleet_manager.py tasks add 2.0 1.5 0 pickup_A
ros2 run rosnav_bot fleet_gui.py
ros2 run rosnav_bot multi_teleop.py
```

---


## 15. Gaussian Splatting capture

Feasibility spike: capture a photo set + exact Gazebo-ground-truth poses for [3D Gaussian Splatting](https://docs.nerf.studio/nerfology/methods/splat.html) — no robot, no COLMAP.

<table align="center">
  <tr>
    <td align="center"><b>Reconstruction fly-through</b></td>
    <td align="center"><b>Fully trained splat, training view</b></td>
  </tr>
  <tr>
    <td><img src="images/gaussian-splat-world-recon.gif" alt="Gaussian Splat reconstruction fly-through" width="420"/></td>
    <td><img src="images/gs_splat_cafe_final.jpg" alt="Fully trained Gaussian Splat, rendered from a training view" width="420"/></td>
  </tr>
</table>

<p align="center"><sub>cafe.world, fully trained splat — 384 captured frames, 30k splatfacto iterations</sub></p>

### A — Capture

```bash
# Gazebo (headless) + the teleportable capture rig, no robot/nav stack
ros2 launch rosnav_bot gs_capture.launch.py world_name:=cafe

# Sweep the waypoint grid, write nerfstudio-format data
ros2 run rosnav_bot gs_capture.py --ros-args \
  -p world_name:=cafe -p out_dir:=/home/asimov/gs_data/cafe
```

### B — Train + view (separate nerfstudio venv)

```bash
source ~/venvs/nerfstudio/bin/activate
ns-train splatfacto --data /home/asimov/gs_data/cafe --pipeline.model.random-init True nerfstudio-data
ns-viewer --load-config outputs/.../splatfacto/<timestamp>/config.yml   # → http://localhost:7007
```

<table align="center">
  <tr>
    <td align="center"><b>Ground truth (Gazebo)</b></td>
    <td align="center"><b>Trained splat — RGB</b></td>
    <td align="center"><b>Trained splat — depth</b></td>
  </tr>
  <tr>
    <td><img src="images/gs_cafe_ground_truth.png" alt="cafe.world ground truth in Gazebo" width="280"/></td>
    <td><img src="images/gs_splat_cafe_1.png" alt="Gaussian Splat reconstruction, RGB" width="280"/></td>
    <td><img src="images/gs_splat_cafe_depth.png" alt="Gaussian Splat reconstruction, depth" width="280"/></td>
  </tr>
  <tr>
    <td colspan="3"><img src="images/gs_splat_cafe_2.png" alt="Gaussian Splat reconstruction close-up" width="860"/></td>
  </tr>
</table>

<p align="center"><sub>cafe.world capture, viewed live in the nerfstudio browser viewer — depth confirms geometry, not just color, is coherent</sub></p>

### C — Or view in RViz instead (Gaussian centers as a colored point cloud)

```bash
# Still in the nerfstudio venv
ns-export gaussian-splat --load-config outputs/.../splatfacto/<timestamp>/config.yml --output-dir splat_export/
# --dataparser-transform is required — without it xyz stays in nerfstudio's
# training-normalized space (~4.5x too small vs. true Gazebo-world meters on
# a real capture), not the file ns-export itself writes; see concepts.md §29b.
python3 src/rosnav_bot/scripts/gs_splat_to_pointcloud.py splat_export/splat.ply splat_points.npz \
    --dataparser-transform outputs/.../splatfacto/<timestamp>/dataparser_transforms.json
deactivate

# Back in the ROS 2 environment
ros2 run rosnav_bot gs_view_pointcloud.py --ros-args -p npz_path:=$(pwd)/splat_points.npz
rviz2 -d src/rosnav_bot/rviz/gs_capture.rviz

# Or the fuller overview config (splat + keepout/speed costmap + semantic
# markers + robot model in one view — see §27-29 in concepts.md):
rviz2 -d src/rosnav_bot/rviz/gs_overview.rviz
```

<table align="center">
  <tr>
    <td align="center"><b>GS splat point cloud (gs_overview.rviz)</b></td>
    <td align="center"><b>World-scaled, alongside robot + 3D lidar (§29b fix)</b></td>
    <td align="center"><b>Camera + costmap + splat + robot (gs_overview.rviz)</b></td>
  </tr>
  <tr>
    <td><img src="images/gs_splat_rviz_overview.png" alt="GS splat point cloud in RViz (gs_overview.rviz)" width="280"/></td>
    <td><img src="images/gs_overview_3d_lidar_wide.png" alt="GS splat, correctly world-scaled, alongside the robot and 3D lidar (see §29b fix)" width="280"/></td>
    <td><img src="images/gs_overview_3d_lidar.png" alt="Camera, costmap and Gaussian Splat overlay in RViz (cafe)" width="280"/></td>
  </tr>
</table>

**Navigation plan:** already wired for a static costmap layer — see [§28](concepts.md#28-gs-costmap-keepout-filter-gs_mask_from_splatpy) (`KeepoutFilter`) and [§30](concepts.md#30-gs-speed-costmap-filter-gs_speed_mask_from_splatpy) (`SpeedFilter`), both driven by `gs_mask_from_splat.py`/`gs_speed_mask_from_splat.py` rasterizing the same Gaussian point cloud into a Nav2 costmap filter mask.

Details → [concepts.md §27](concepts.md#27-gaussian-splatting-capture-rig-gs_capturepy).

---

## 16. AI training (YOLO · Gaussian Splat keepout · RL)

Three research pipelines that plug into the existing stack. Core SLAM/Nav2 stay classical.

### A — YOLO fine-tune

```bash
# Collect frames (camera up)
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe enable_camera:=true
ros2 run rosnav_bot yolo_collect.py --ros-args -p out_dir:=$HOME/yolo_data/cafe -p max_frames:=200
# annotate labels/*.txt (YOLO format), then:
python3 src/rosnav_bot/scripts/yolo_train.py --data $HOME/yolo_data/cafe/dataset.yaml --epochs 50

# smoke (no Gazebo)
python3 src/rosnav_bot/scripts/yolo_train.py --smoke

# deploy
ros2 launch rosnav_bot slam_nav.launch.py enable_yolo:=true \
  yolo_model:=runs/detect/rosnav_yolo/weights/best.pt
```

### B — Gaussian Splat → Nav2 keepout

```bash
# full capture → ns-train → mask (needs nerfstudio venv)
bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe

# or mask-only from an existing points.npz
MASK_ONLY=1 NPZ=$HOME/gs_data/cafe_points_final.npz \
  bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe

ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe \
  gs_keepout_mask:=src/rosnav_bot/maps/gs_keepout_cafe_final.yaml
```

### C — RL local planner (PPO)

Trains offline on a map PGM (no Gazebo). Deploys as a research `/cmd_vel` source.

```bash
pip install stable-baselines3 gymnasium   # optional; default trainer is pure torch
python3 src/rosnav_bot/scripts/train_ppo.py --smoke
python3 src/rosnav_bot/scripts/train_ppo.py \
  --map src/rosnav_bot/maps/map_maze.yaml --timesteps 200000 --out runs/rl/ppo_maze

# with robot up (disable Nav2 controller or remap cmd_vel when testing)
ros2 run rosnav_bot rl_policy_node.py --ros-args \
  -p model_path:=runs/rl/ppo_maze/ppo_scan_nav.pt -p goal_x:=2.0 -p goal_y:=1.0
```

`train_ppo.py` defaults to a pure-PyTorch PPO (`--backend torch`). `--backend sb3` needs a working stable-baselines3 build.

---

## Standalone tools

Each works on any Nav2 stack: [nav2_doctor](https://github.com/darshmenon/nav2_doctor) (why isn't my robot moving?) · [nav_explore_eval](https://github.com/darshmenon/nav_explore_eval) (score an exploration run) · [nav2_fault_inject](https://github.com/darshmenon/nav2_fault_inject) (test recovery) · slam_doctor (is my SLAM healthy?) · nav_bench_kit (compare benchmark trials, guard shared-machine runs; local, not published yet). Copies and tests: `src/rosnav_bot/tools/`.

To use the released versions on your own robot, source ROS 2 first, then (in a virtual environment made with `--system-site-packages`):

```bash
pip install nav2_doctor slam-doctor nav_explore_eval nav2_fault_inject
nav2_doctor --once 10      # watch 10 s, then name a likely cause
```

Unit tests (no simulator, ~1 min, same as CI): `src/rosnav_bot/scripts/run_tests.sh`

---

## 17. Fixes

| Problem | Try |
|---|---|
| Plugin FATAL | Source the right `$ROS_DISTRO` |
| No motion | `ros2 topic hz /cmd_vel` · keep `safety:=true` |
| Map not saved | `explore:=true` · multi-SLAM: `-t /map_merged` |
| TF / no frontiers | Kill stale `gz` / `ros2` processes · cold-start deadlock and 3D-lidar leaked/unreachable frontiers are fixed (goal_pullback relaxes on a tiny known-free region; suspicious oversized clusters behind thin walls are penalized) — see `frontier_coordinator.py` / `frontier_explorer.py` |
| Robot stops, `Transform data too old` floods, map stuck | Run ≤3 sims at once · stop a sim with Ctrl+C, not `kill -9` · clear leftovers: `src/rosnav_bot/scripts/clean_fastdds_shm.sh --delete` (dry run without the flag) · still floods? try `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (0 errors in one hospital run, still being tested) |
| Invisible robots | `colcon build --symlink-install && source install/setup.bash` |
| YAML change ignored | Symlink install + relaunch; edit the correct Humble/Jazzy / drive-type file |
| Dock sees nothing | Set `enable_camera:=true` |
| YOLO missing | `pip install ultralytics` |
| LLM fails | `ollama serve` + `ollama pull llama3.1` · start `station_server.py` for dock/undock |

---

```
Fleet mgmt  →  Nav2 + SLAM/AMCL  →  Gazebo Harmonic + ros-gz bridge
```

<div align="center">

Made by [@darshmenon](https://github.com/darshmenon) · [Blog](https://medium.com/@darshmenon02/mastering-ros-2-navigation-from-slam-mapping-to-autonomous-obstacle-avoidance-7446e4ff049a) · [concepts.md](concepts.md)

</div>
