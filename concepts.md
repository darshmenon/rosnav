# ROS 2 Navigation Concepts

A reference guide covering every concept used in this project.

---

## 1. ROS 2 Basics

### Nodes
A **node** is a single executable process in ROS 2. Each node does one thing (e.g., read LiDAR, compute path, drive motors). Nodes communicate via topics, services, and actions.

### Topics
**Topics** are named data channels. A node **publishes** data; other nodes **subscribe** to it.
- `/scan` — LiDAR distance readings
- `/odom` — robot wheel odometry
- `/cmd_vel` — velocity commands sent to the robot

### TF (Transform Tree)
TF tracks the **position of every frame** (coordinate system) relative to every other:
- `map → odom → base_link → laser_frame` (lidar)
- `base_link → imu_link` (IMU, used by Cartographer)
- `base_link → camera_link` (RGB / RGB-D when enabled)
- Lets Nav2 know where the robot is in the world at any moment.

### Actions
**Actions** are long-running tasks with feedback (e.g., "navigate to pose").
Nav2 exposes `navigate_to_pose` and `follow_waypoints` as action servers.

---

## 2. Gazebo Harmonic

A physics simulator that models the robot's body, wheels, sensors, and environment.
The **gz_bridge** translates Gazebo topics to ROS 2 topics and back.
Config is selected by `_common.gz_bridge_yaml(lidar_type, enable_rgbd)`:

| Config | When |
|---|---|
| `gz_bridge.yaml` | Default 2D lidar (+ optional RGB) |
| `gz_bridge_3d.yaml` | `lidar_type:=3d` (no empty `/scan` bridge) |
| `gz_bridge_rgbd.yaml` | `enable_rgbd:=true` / `slam_algo:=vslam`\|`multisensor` |
| `gz_bridge_3d_rgbd.yaml` | 3D lidar + RGB-D (`multisensor` with `lidar_type:=3d`, etc.) |

Typical ROS topics after bridging:
- `/scan_raw` ← Gazebo `/scan` (2D lidar only)
- `/points` ← Gazebo `/points/points` (3D lidar PointCloudPacked)
- `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/depth/points` (RGB-D)
- `/cmd_vel_safe` (ROS) → Gazebo `/cmd_vel` (motors)
- `/odom`, `/tf`, `/clock`, `/imu`

---

## 3. SLAM (Simultaneous Localisation and Mapping)

SLAM builds a map while tracking the robot inside it. Every backend here still
publishes a 2D `nav_msgs/OccupancyGrid` on `/map` (plus `map→odom` TF) so Nav2
is unchanged — only the mapper behind `/map` swaps.

### Mapping vs navigating on a saved map

| Mode | Arg | What runs |
|---|---|---|
| Live mapping (default) | `slam:=true` | Chosen `slam_algo` builds `/map`; Nav2 follows |
| Nav on saved map | `slam:=false` | `map_server` + **AMCL** (or RTAB localize if `slam_algo:=vslam` + `rtabmap_db`) |
| Explore while mapping | `explore:=true` (needs `slam:=true`) | Frontier explorer sends Nav2 goals into unknown |
| SLAM backend | `slam_algo:=…` | See matrix below |

```bash
# Build the map (SLAM on)
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital

# Auto-explore and progressively save
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true

# Navigate on the saved map (SLAM off → AMCL)
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital slam:=false
# Maps autosave to ~/.ros/rosnav_maps/map_<world> when explore:=true (copy into src/rosnav_bot/maps/ to keep)
```

Fleet equivalent: `multi_robot.launch.py` uses `explore:=true/false` and optional
`slam_mode:=single|multi` (see §10).

### Algorithm matrix (`slam_algo`)

| `slam_algo` | Package | Sensors | When to use |
|---|---|---|---|
| `2d` (default) | **slam_toolbox** | `/scan` + `/odom` | Indoor 2D mapping; default / most tested |
| `cartographer` | **cartographer_ros** | `/scan` + `/odom` + **`/imu`** | Strong loop closure; apt: `ros-$ROS_DISTRO-cartographer-ros` |
| `3d` | **rtabmap_slam** | `/points` + RGB + `/odom` | Needs `lidar_type:=3d`; ICP + RGB place recognition |
| `vslam` | **rtabmap_slam** | **RGB-D** + `/odom` | Textured worlds; can localize from a `.db` (no AMCL) |
| `multisensor` | **rtabmap_slam** | **RGB-D + lidar** + `/odom` | Lidar ICP + depth occupancy + visual cues |
| `cslam` | **cslam** + RTAB | `/points` (fleet) | Swarm-SLAM; `link_third_party.sh --cslam` + `lidar_type:=3d` |
| `orbslam3` | **ORB-SLAM3** (sidecar) + `orb_slam3_occupancy_bridge.py` | RGB-D | Feature-based VSLAM; tracker runs in a separate Docker/bare-metal process — see below |

Missing optional packages fall back to `2d` (or `3d` for `cslam`) with a launch warning.

### ORB-SLAM3 (`slam_algo:=orbslam3`)

The ORB-SLAM3 tracker itself runs outside this launch file's process tree —
in `docker/orb_slam3/` (Docker) or via `docker/orb_slam3/build_bare_metal.sh`
(no Docker) — because it has no ROS distro apt package (from-source OpenCV 4.4
+ Pangolin + native build, ~30-60 min) and is GPLv3 vs. `rtabmap_slam`'s BSD.
Recipe re-derived from
[suchetanrs/ORB-SLAM3-ROS2-Docker](https://github.com/suchetanrs/ORB-SLAM3-ROS2-Docker)
(a working reference build), with rosnav_bot's own camera topics, frames, and
computed intrinsics swapped in — see `docker/orb_slam3/README.md`.

`slam_algo:=orbslam3` starts `scripts/orb_slam3_occupancy_bridge.py`, which
turns the sidecar's `map->odom` TF + the depth camera into a real
`nav_msgs/OccupancyGrid` on `/map` (Bresenham ray-traced free space, height-
band occupied endpoints) — ORB-SLAM3 itself only publishes a sparse
feature-point map, not an occupancy grid, so Nav2/the frontier explorer would
have nothing to consume without this bridge. `slam:=` is ignored for this
backend (the sidecar owns its own mapping-vs-localizing state via
`System.SaveAtlasToFile`/`LoadAtlasFromFile`); `/map` stays all-unknown until
the sidecar starts publishing:

```bash
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=orbslam3 world_name:=cafe explore:=true
docker compose up orb_slam3          # separate terminal — see docker/orb_slam3/README.md
```

**vs. `slam_algo:=vslam` (RTAB-Map RGB-D):**

| | RTAB-Map (`vslam`) | ORB-SLAM3 (`orbslam3`) |
|---|---|---|
| Registration | Depth ICP + visual bag-of-words loop closure | Pure ORB feature tracking + bundle adjustment |
| Process | In-process node (`slam_nav.launch.py`) | Separate container/process + this repo's occupancy bridge |
| Integration | Native colcon package, apt-installable | Separate Docker/bare-metal build |
| License | BSD | GPLv3 |
| Occupancy grid for Nav2 | Built into RTAB-Map (`Grid/Sensor=1`) | `orb_slam3_occupancy_bridge.py`'s own ray-traced grid — simpler than RTAB-Map's, good enough for costmaps/exploration |
| Multi-session map reuse | `rtabmap_db` (SQLite) | `System.SaveAtlasToFile`/`LoadAtlasFromFile` |
| Best fit here | Default VSLAM choice — one process, native build | Tracking-robustness comparison against RTAB-Map, or when you specifically want ORB-SLAM3's tracker |

**Verified working end-to-end** (2026-08-25, bare-metal build): with
`slam_algo:=orbslam3` running and the ORB-SLAM3 sidecar tracking against the
sim's camera, `/map` filled in with real occupied/free cells (not just
unknown) and Nav2's `global_costmap` matched it exactly — confirming the
whole chain (tracker → `map->odom` TF → `orb_slam3_occupancy_bridge.py` →
`/map` → Nav2) actually works, not just that the pieces start without
crashing.

**Bugs found and fixed getting there** — none of these are hypothetical,
each one broke a real run:

1. **Sophus header missing at colcon-build time.** ORB_SLAM3's own
   `build.sh` runs `make install` for its vendored Sophus with no
   `CMAKE_INSTALL_PREFIX`, defaulting to `/usr/local`. In the reference
   Docker image (root user) this silently succeeds, and `/usr/local/include`
   is on GCC's default search path anyway — so it "just works" there with no
   `find_package` plumbing. As a non-root bare-metal user it fails
   permission-denied, *silently* (no `set -e` in their `build.sh`), leaving
   `sophus/se3.hpp` uninstalled anywhere → `orb_slam3_ros2_wrapper`'s colcon
   build fails with `fatal error: sophus/se3.hpp: No such file or
   directory`. Fix (`build_bare_metal.sh`): explicitly
   `cmake --install Thirdparty/Sophus/build --prefix "$PREFIX"` after
   `build.sh` runs — no rebuild needed, just installs from the
   already-built tree.
2. **Hardcoded Docker paths in CMake and every sensor-mode launch file.**
   `orb_slam3_ros2_wrapper/CMakeModules/FindORB_SLAM3.cmake` hardcodes
   `set(ORB_SLAM3_ROOT_DIR "/home/orb/ORB_SLAM3")` — a plain `set()`, not an
   environment-variable read, despite its own comment claiming otherwise.
   `rgbd.launch.py` (and `rgbd_imu`/`mono`/`mono_imu`/`stereo`/`stereo_imu`)
   separately hardcode `/home/orb/ORB_SLAM3/Vocabulary/ORBvoc.txt` and
   `/root/colcon_ws/src/orb_slam3_ros2_wrapper/params/...` for the vocabulary
   and settings-file arguments passed to the node. Both match the Docker
   image's fixed layout exactly, so nothing breaks there — but bare-metal
   clones to `$HOME/orb_slam3_src`/`$HOME/orb_slam3_ws`, so the node dies
   immediately with `Failed to open settings file at: /root/colcon_ws/...`.
   Fix: `build_bare_metal.sh` `sed`-patches both the CMake file and every
   launch file's hardcoded strings in the local clone after cloning (not
   upstream).
3. **`visualization: true` crashes on startup.** ORB_SLAM3's `Viewer::Run()`
   (started when `System`'s `bUseViewer` — this repo's `visualization` ROS
   param — is true) bundles the Pangolin 3D map view together with a plain
   `cv::namedWindow`/`imshow` "Current Frame" debug window in the same
   function. The latter needs GTK-enabled OpenCV; this repo's OpenCV 4.4
   build deliberately skips GTK/GStreamer dev headers (ORB-SLAM3 doesn't use
   OpenCV's own video I/O) → `terminate called after throwing... OpenCV...
   Rebuild the library with ... GTK+ ... support`. Since the flag bundles
   both windows together, keeping the Pangolin view without rebuilding
   OpenCV isn't possible without patching `Viewer.cc` — not done here. Fix:
   `docker/orb_slam3/params/rosnav_rgbd_ros_params.yaml` defaults
   `visualization: false`; flip it only after rebuilding OpenCV with
   `libgtk-3-dev` present before the cmake configure step.
4. **`colcon build` ignored `BUILD_JOBS`.** `cmake --build ... -j"$BUILD_JOBS"`
   controls the manual OpenCV/Pangolin build steps, but colcon's own
   `make` invocation for the ROS packages runs at full `nproc` regardless —
   confirmed via `ps aux` showing `-j22` even with `BUILD_JOBS=1` requested.
   Fix: `export MAKEFLAGS="-j${BUILD_JOBS}"` before the `colcon build` call,
   which `make` (the underlying build tool for `ament_cmake` packages)
   reads directly.
5. **`orb_slam3_occupancy_bridge.py`'s own bug**: `Time(msg=msg.header.stamp)`
   isn't valid rclpy API (`TypeError: Time.__init__() got an unexpected
   keyword argument 'msg'`) — crashed the bridge node on the very first
   depth frame, so `/map` never appeared even though everything upstream
   was healthy. Fix: `Time.from_msg(msg.header.stamp)`.

### Sensors & TF

```
map → odom → base_link → laser_frame | imu_link | camera_link
```

- **2D lidar** — filtered `/scan` feeds slam_toolbox / Cartographer / multisensor.
- **3D lidar** — `lidar_type:=3d` → `/points`; `pointcloud_to_scan.py` still feeds `/scan` for Nav2.
- **IMU** — `urdf/imu.xacro` on every chassis; Cartographer tracks `imu_link`.
- **RGB / RGB-D** — forced for `3d` (RGB), `vslam`, and `multisensor`.

Wheel odom from Gazebo remains the sole `odom→base_link` publisher for every
backend (no separate ICP/visual odometry node) — avoids a two-parent TF conflict.

### slam_toolbox (`slam_algo:=2d`)

Default. Params: `config/mapper_params_online_async.yaml` (and multi-robot variants).

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true
```

**Scan-matching instability fix (2026-08-26):** feature-poor/symmetric geometry
(empty rooms, warehouse shelf rows) gives correlative scan matching many
near-equally-good but wrong orientations — confirmed live in `empty_room.world`:
`map`→`odom` yaw wandered continuously in a ~26-86° band, never settling, for
the entire run. Tightened `mapper_params_online_async.yaml`'s local/loop-match
response thresholds and narrowed `correlation_search_space_dimension`
(1.5→1.0) / `loop_search_space_dimension` (8.0→4.0); disabled
`use_response_expansion`. Verified: same run now converges to one correction
and holds flat. This tuning was previously warehouse-only (a separate
`mapper_params_online_async_warehouse_stable.yaml` override) but the failure
mode isn't warehouse-specific, so it's now the default — that override file
was removed.

### Cartographer (`slam_algo:=cartographer`)

Google Cartographer 2D submaps + pose-graph. Launch starts `cartographer_node` +
`cartographer_occupancy_grid_node` (`/map`). Lua: `config/cartographer/rosnav_2d.lua`
(IMU) and `rosnav_2d_no_imu.lua`. Upstream includes are merged at runtime from
`cartographer_ros/configuration_files`.

```bash
sudo apt install ros-$ROS_DISTRO-cartographer-ros
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=cartographer explore:=true
```

### RTAB-Map lidar (`slam_algo:=3d`)

Requires `lidar_type:=3d`. ICP on `/points`; RGB (no depth) for bag-of-words loop
closure only. Always projects 2D `/map` for Nav2; `octomap:=true` also fills
`/octomap_binary` / `/octomap_full`.

Ground is removed by height (`Grid/NormalsSegmentation=false`, `Grid/MaxGroundHeight=0.08`): in the maze, 600 s run, 3026 wall cells, 100% within 10 cm of the true wall (was 86%, 277 ghost cells >0.5 m from any wall, now 0). One run, one world.

```bash
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=3d explore:=true
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=3d octomap:=true
```

### RTAB-Map visual (`slam_algo:=vslam`)

Forces `enable_rgbd:=true`. Visual registration (`Reg/Strategy=0`), occupancy from
depth (`Grid/Sensor=1`). Prefer textured Fuel worlds (`cafe`, …). Details also in §13.

```bash
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=vslam world_name:=cafe \
  rtabmap_db:=src/rosnav_bot/maps/rtabmap_cafe.db explore:=true
ros2 launch rosnav_bot slam_nav.launch.py slam:=false slam_algo:=vslam \
  rtabmap_db:=src/rosnav_bot/maps/rtabmap_cafe.db   # RTAB replaces AMCL
```

### Camera-only obstacle sensing (`scan_source:=camera`)

`scripts/depth_to_scan.py` turns the RGB-D depth image into `/scan_raw`, so Nav2, the laser filters and
the frontier explorer run with the lidar bridge entry dropped. Unlike the stock `depthimage_to_laserscan`
(one image row), every pixel is projected with the camera pitch and mount height; floor points are
discarded and only points 0.08-0.9 m above the floor count, nearest per bearing bin. Needs numpy only, so it
runs on Humble and Jazzy (checked in `ros:jazzy-ros-base`). The camera FOV is 90 deg, so expect more spin recoveries than with a 360 deg lidar.

```bash
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=vslam scan_source:=camera world_name:=cafe explore:=true
```

Headless check 2026-12-25 (cafe, one run, domain 231, about 2 min): 4 frontier goals reached, map reached ~30k known cells (222x215). Not yet compared with the lidar baseline or scored against truth. Unit tests: `test/test_depth_to_scan.py`.

**Same-duration A/B (cafe, 330 s each, one run each, `slam_algo:=vslam`):** lidar scan 48,951 known cells / 3 goals; depth-camera scan 51,079 known cells / 6 goals. Scored with `nav_explore_eval score --align --rotate`: coverage 28.4% (lidar) vs 35.9% (camera), wall F1 11.7 vs 16.6, signed wall offset -0.01 vs +0.02 m. Those scores used a truth map built WITHOUT the cafe model (an empty rectangle), so they only compare the two runs. Build the real one with `nav_explore_eval truth-from-world src/rosnav_bot/worlds/cafe.world --out T --model-path src/rosnav_bot/models/fuel` (116.9 m2 explorable, real walls and tables); rescored numbers are in the H-vs-S note. Single runs: not proof that the camera is better.

**Odometry variance (RTAB-Map, TF odometry).** RTAB-Map assumes a constant variance (`odom_tf_linear_variance` / `_angular_`, default 0.001, 3 cm sigma) and rejects a loop closure when a link's graph error exceeds `RGBD/OptimizeMaxError` (3) sigma (`CoreWrapper.cpp`, `Rtabmap.cpp`, read by a research agent on `humble-devel` / 0.21.4, so line numbers are approximate). `RTAB_ODOM_VAR` env overrides it. A/B 0.001 vs 0.01 (cafe, camera scan, 4 min, two runs each): run 1 favoured 0.01 (rejected closures 9 -> 0), the repeat reversed it (4 -> 28), so the effect is smaller than run-to-run noise and the default stays 0.001. `scripts/odom_variance_calibrator.py` measures the real per-link odometry error against `/ground_truth` and recommends `(p99 error / 3)^2`; in the sim the error is 0.2 cm median / 0.3 cm p99 per 10 cm link, so it recommends the 0.001 floor: the sim's wheel odometry is not what rejects closures, the visual links are. On a real robot with slip it would give a larger value. Tests: `test/test_odom_variance_calibrator.py`.

**Camera exploration options (unit-tested, NOT yet measured in the sim; both default off).** `goal_yaw_mode:=best_view` sends each frontier goal with the heading whose occlusion-aware cone (`info_gain_fov:=1.57` for the 90 deg camera) sees the most unknown space instead of identity (`scripts/camera_explore.py::best_goal_yaw`, hook `FrontierExplorer._goal_yaw`). `track_blind_weight:=N` (needs `feature_viz:=true`) learns where visual tracking was OK/WEAK/LOST per place and heading from `/track_quality` and subtracts `N * mean blindness along the straight approach` from a frontier's score (`TrackQualityMap`). The ideas follow recent perception-aware / limited-FOV exploration papers (arXiv 2603.15605, 2302.02293) but the combination here (online-learned, heading-dependent, ground robot, any SLAM backend) was not found in the sources read; that is not an exhaustive search. No code was copied from those papers (FUEL and iRotate are GPL). Tests: `test/test_camera_explore.py`, two hook tests in `test/test_frontier_explorer.py`.

*Overlap, 2026-12-25:* another session added `scripts/trackability_core.py` / `trackability_map.py` (`trackability_weight` in `frontier_coordinator.py`, world-fixed grid, no heading, also drives a speed scale). `track_blind_weight` is the single-robot, heading-dependent variant. Both are opt-in, default off, and neither is measured in the sim yet; pick one after a recorded comparison.

**`vslam_variant:=S`** = variant H with the occupancy grid built from `/scan` (use with `scan_source:=camera`). Compared with H in the cafe (4 min each, `scan_source:=camera`) and scored against the REAL cafe truth (`--model-path src/rosnav_bot/models/fuel`), 3 valid runs each (H run 1 was redone after an invalid first try: another launch shared its ROS domain). Wall F1 S 33.1 / 43.7 / 26.0 (mean 34.2) vs H 22.6 / 25.4 / 18.8 (mean 22.3); false-free walls S 4.2 % vs H 23.9 % (mean); `map->odom` jumps per run S 1 / 0 / 2 vs H 4 / 6 / 5; rejected loop closures S 2 / 4 / 0 vs H 1 / 37 / 10. H covers more area (about 56 % vs 40 %), but part of it is real walls marked free. Another session independently saw H's map->odom jumps ((-1.9,-1.1,45 deg) then (-4.2,-8.2,-175 deg)). So **`vslam_variant:=auto` (the new default) picks S with `scan_source:=camera` and H otherwise** (`_common.resolve_vslam_variant`); set the letter explicitly to override. Smoke-tested once with the default: variant=S, 3 goals accepted, 0 dead processes. Three runs per arm on one world: indicative, not proof. **S does not remove the jumps:** a separate session ran S with `RTAB_ODOM_VAR=0.01`, max speed 0.3, 150 s: `map->odom` stayed ~0 for ~100 s, then jumped to y=-4.1 m and settled at (0.09, -3.86, 4.6 deg), with doubled walls. So a late large loop-closure correction after visual drift is still open; the next step is to find which link causes it (log RTAB-Map's loop-closure id pair and the odometry drift just before it).

**Map jumps fixed (2026-12-28).** `map_jump_guard` showed each large `map->odom` jump landing 0.0 s after an accepted loop closure between two distant, look-alike cafe nodes (e.g. 401->153 shifted the map 4.5 m), not after visual drift. Variants H and S now set `RGBD/MaxLoopClosureDistance=1.0` and `Optimizer/Robust=true` (the wheel odometry is far better than 1 m, so any closure that moves the map more than that is wrong). Clean 5 min cafe runs, camera scan: default 10 and 12 jumps, with the fix 0 and 0 (goal counts 11-14 either way); a long camera-scan run (46 goals, well over 40 minutes of mapping) had 0 jumps, wall F1 36.1, false-free walls 12 %, coverage 53 %, and a clean map (one run). Lidar scan, 330 s, scored on the real cafe truth (one run each): H 12 jumps, wall F1 18.5, false-free walls 27.9 % -> with the fix 0 jumps, F1 31.7, false-free 10.5 %. Camera scan with the fix: 0 jumps, F1 39.6, false-free 1.8 %, coverage 45 % against 61 % for lidar. A leftover Gazebo server on the same ROS domain had contaminated earlier runs, so check for `gz sim` processes by domain before each run.

**Scan gate and +inf:** `scan_quality_gate` counts every non-finite beam as bad, which suits a 360 deg lidar but rejected clear 90 deg camera views (all +inf, 17.6% of scans in one recording). `inf_is_free:=true` (set automatically for `scan_source:=camera`) counts +inf as a valid free return; NaN (no depth return) is still unknown and still rejected when most of the scan is NaN. Tests: `test/test_scan_quality_gate_inf.py`.

`feature_viz:=true` (`scripts/feature_track_viz.py`) draws ORB features, RANSAC-filtered frame-to-frame tracks, a TRACKING OK/WEAK/LOST state and a mini-map of the camera scan on `/features_image`; `feature_video:=/path.mp4` records it (fragmented mp4, playable even if the run is killed). Test: `test/test_feature_track_viz.py`. Signed wall offset (`wall_offset_mean_m`, `wall_mad_m`, `wall_stray_pct`) is now part of `nav_explore_eval` scores.

### Multi-sensor RTAB-Map (`slam_algo:=multisensor`)

One RTAB-Map node: RGB-D **and** lidar (`Grid/Sensor=2`, ICP `Reg/Strategy=1`).
Default 2D `/scan`, or `lidar_type:=3d` for `/points`.

```bash
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=multisensor explore:=true
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=multisensor explore:=true
```

### Swarm-SLAM (`slam_algo:=cslam`)

Multi-robot only (`multi_robot.launch.py slam_mode:=multi lidar_type:=3d`). Needs
the optional `cslam` package.

```bash
bash src/rosnav_bot/scripts/link_third_party.sh --cslam
colcon build --packages-up-to cslam
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi lidar_type:=3d slam_algo:=cslam
```

### Benchmarking algorithms

`scripts/benchmark_slam.sh` runs each algo headless with the same world +
`explore:=true` budget, then `benchmark.py` (`mode:=slam`) logs coverage % and
time-to-converge → `/tmp/rosnav_slam_bench/<stamp>/comparison.md`. This compares
*algorithms* (`slam_algo:=2d|cartographer|...`, §3 above); to compare
slam_toolbox's own run modes instead, use `slam_toolbox_mode:=online_async|
online_sync|lifelong` on `slam_nav.launch.py` (`online_async`, the default, drops
scans under load; `online_sync` blocks and processes every scan; `lifelong` adds
long-term memory/eviction for revisited areas — falls back to `online_async` with
a log line if `lifelong_slam_toolbox_node` isn't installed).

```bash
./src/rosnav_bot/scripts/benchmark_slam.sh
WORLD=maze DURATION_S=90 ALGOS="2d cartographer multisensor" ./src/rosnav_bot/scripts/benchmark_slam.sh

# Manual (stack already running)
ros2 run rosnav_bot benchmark.py --ros-args \
  -p mode:=slam -p label:=carto -p duration_sec:=120 -p out_dir:=~/rosnav_benchmarks

# Diff N JSON reports offline — also writes comparison PNG charts + a single
# self-contained HTML dashboard (comparison.html) next to the first input,
# unless matplotlib isn't installed (table-only fallback) or -p charts:=false.
ros2 run rosnav_bot benchmark.py --ros-args -p mode:=report \
  -p inputs:="['~/rosnav_benchmarks/2d_slam.json','~/rosnav_benchmarks/carto_slam.json']"
```

`benchmark.py` also has `mode:=nav` (goal timing/speed/efficiency/recoveries —
compare `controller:=dwb|mppi|rpp`, §7 below), `mode:=localization` (AMCL
covariance trace), and `mode:=accuracy` (drift, + RMSE/max error if a
ground-truth topic is bridged — compare `localization_filter:=ekf|ukf`, §6),
not only mappers (see §6b for EKF vs UKF). Typical controller comparison:

```bash
# Run once per controller (each launched separately, same world/goals)
ros2 launch rosnav_bot slam_nav.launch.py world_name:=maze slam:=false controller:=dwb &
ros2 run rosnav_bot benchmark.py --ros-args -p mode:=nav -p label:=maze_dwb \
  -p goals_file:=src/rosnav_bot/config/waypoints.yaml
# ...repeat with controller:=mppi -> label:=maze_mppi, controller:=rpp -> label:=maze_rpp

# Then compare all three
ros2 run rosnav_bot benchmark.py --ros-args -p mode:=report \
  -p inputs:="['~/rosnav_benchmarks/maze_dwb_nav.json','~/rosnav_benchmarks/maze_mppi_nav.json','~/rosnav_benchmarks/maze_rpp_nav.json']"
```

EKF vs UKF is the same pattern with `mode:=accuracy` and
`localization_filter:=ekf|ukf` instead of `controller:=...`.

**Verified (2026-09-10):** ran `mode:=slam` on `cafe` (headless, driven manually
~27s) — clean result: 38.3% coverage, converged (98% threshold logic) at t=6.5s
into visible-area growth, `cafe_slam_slam.json`. No issues.

Ran `mode:=nav` on `cafe` (`slam:=false`, AMCL) and found two real gotchas:
1. `src/rosnav_bot/config/waypoints.yaml` referenced above **did not exist** at the time (a small sample, `waypoints: [[x, y, yaw_deg], ...]` or `locations.yaml` names, was added 2026-12-26: a 1 m square near the map origin, edit it for your world) —
   when the file is missing `_load_goals()` silently falls back to a hardcoded generic square
   `(2,0)→(2,2)→(0,2)→(0,0)`. In `cafe` that path runs through furniture near
   spawn; the robot got physically wedged (`controller_server: Failed to make
   progress`, zero twist, explore_lite also gave up early against the same
   obstacle in an earlier exploration run). Use a `goals_file:=` with modest,
   near-spawn waypoints for this world instead of relying on the fallback.
2. Controller timing comparisons on this benchmark run were confounded by
   variable simulation real-time-factor from other concurrent processes on
   this shared machine (§28/§29 note the same effect) — one `dwb` run finished
   goal 1 in 21s/0 recoveries, another in 73s/3 recoveries; `mppi` didn't
   finish goal 1 within 150s in one run. Not a reliable dwb-vs-mppi verdict —
   re-run controller comparisons in a quiet window before trusting the numbers.

---

`scripts/benchmark_vslam_variants.sh` accepts `EXTRA_ARGS` (appended launch args, e.g. `EXTRA_ARGS="controller:=rpp"` to pair a SLAM variant with a controller) and retries the end-of-run `map_saver` up to 3 times. Score its saved maps with `nav_explore_eval score <map.yaml> <truth.yaml> --align --rotate` (truth from `nav_explore_eval truth-from-world <world>`). `nav_explore_eval` now also reports translational RPE over 1 m of path next to ATE.

### Statistical & stress benchmarks (scripts/)

Single runs are noise; these add repeats, ablations and stress. All run headless in an
isolated random `ROS_DOMAIN_ID` and kill only their own domain's processes. Helpers live in
`scripts/common_bench.sh`. Every `benchmark.py` JSON now carries a `provenance` block
(git commit, dirty flag, ROS env) so a number can be traced to a run.

| Script | What it answers |
|---|---|
| `benchmark_explore_trials.sh` | N seeded trials per explorer arm (spawn yaw from seed) → coverage mean ± 95% CI |
| `benchmark_ablation.sh` | Turns off hysteresis / suspicious-frontier penalty / clearance / failed-cooldown one at a time (via `explorer_params:='{"hysteresis_gain":0.0}'`) |
| `benchmark_scaling.sh` | Coverage + peak load vs robot count (`SIZES="1 2 4 8"`), optionally × `ALLOC="greedy hungarian"` |
| `benchmark_fault_injection.sh` | Kills controller/planner/SLAM/scan gate/coordinator mid-run; coverage vs no-fault baseline |
| `benchmark_nav_matrix.sh` | Planner × controller; `EXTRA_LAUNCH='dynamic_obstacles:=2'` repeats it with moving obstacles |
| `smoke_ci.sh` | Short pass/fail gate (exit code) for CI: boot + coverage ≥ `MIN_COVERAGE` |
| `plot_run_paths.py` | Trajectory overlay + visit-density heatmap from logged odom CSVs |

`multi_robot.launch.py allocation:=hungarian` makes `frontier_coordinator` assign idle robots
to frontiers by optimal joint assignment (scipy `linear_sum_assignment`) instead of greedy
per-robot order; conflicts within `assign_radius` are dropped and fall back to greedy.
Unit-tested in `test/test_frontier_coordinator_allocation.py`.

### Hungarian vs greedy, offline benchmark (2026-11-23)

`scripts/bench_frontier_allocation.py` (tested by `test/test_bench_frontier_allocation.py`) compares the two allocators on
random scenarios, no robot and no ROS graph. **The score model is synthetic** (`value + 12 - 0.5 * distance`, value uniform
in [1, 10]), not the production scorer, so these are allocator numbers, not exploration results. 500 scenarios per row,
seeds 0 to 499, `assign_radius` 1 m. Raw outputs are in `docs/frontier_allocation/`. Commands:
`python3 bench_frontier_allocation.py 500 hungarian_reserved --dist <base|large|eight|fewer|clustered>`.

| distribution | gain (sum) | better / equal / worse | per-scenario min | conflicts |
|---|---|---|---|---|
| base: 15x15 m, 2-6 robots, 3-12 frontiers | +3.16% | 67.2% / 31.2% / 1.6% | -3.61% | 0 |
| large: 40x40 m, 2-6 robots, 5-30 frontiers | +1.84% | 38.8% / 61.0% / 0.2% | -2.49% | 0 |
| eight: 8 robots, 8-16 frontiers | +3.72% | 97.2% / 1.2% / 1.6% | -0.98% | 0 |
| fewer: 3-8 robots, fewer frontiers than robots | +10.28% | 87.2% / 12.4% / 0.4% | -3.21% | 0 |
| clustered: 6-14 frontiers in 2-3 tight clusters | +1.98% | 67.6% / 26.4% / 6.0% | -3.99% | 0 |

The gain stays positive in all five, but it is small where robots have plenty of far-apart frontiers (large map: median
per-scenario gain 0.00%, most scenarios tie) and Hungarian is occasionally worse in a single scenario (up to -4%), most often
with clustered frontiers (6.0% of scenarios). Caveats: offline and synthetic, not a robot run. The first figure we saw, +6.81%
on `base`, was **inflated by duplicate goals** (the pre-fix code let a fallback robot take a goal also planned for another robot:
88 conflicting pairs in 74 of 500 scenarios; `hungarian` mode in the script imitates that). The reservation fix
(`_assign_idle`, commit 10779e4) removed them and the honest figure is +3.16%.

**With the coordinator's own scorer** (`--scorer utility|weighted`, `FrontierCoordinator._score_frontier` at node defaults;
frontier attributes still random, straight-line distance, `_pick` filters not applied). Current code vs greedy, 500 scenarios
each, 0 conflicting goals everywhere. Scores can be negative, so the table shows what changed physically:

| distribution | travel distance, utility | travel distance, weighted | Hungarian worse (utility / weighted) |
|---|---|---|---|
| base | -8.94% | -16.96% | 1.2% / 0.6% |
| large | -4.85% | -6.94% | 0.6% / 0.2% |
| eight | -11.81% | -23.48% | 4.4% / 3.0% |
| fewer | -36.84% | -41.44% | 0.2% / 0.2% |
| clustered | -3.83% | -10.41% | 9.8% / 6.0% |

Total frontier size assigned changes by less than 1% in every cell. So under these scorers the joint assignment mostly saves
travel for the same frontiers. "Worse" counts scenarios with a lower total score than greedy.

Caveat: `benchmark.py mode:=slam` coverage is relative to the *current* map grid, which grows
with SLAM, so `time_to_converge_sec` can read tiny (a few seconds) even though the world is
mostly unexplored — compare coverage across arms, not absolute percentages.

## 6b. Localization Filter — EKF vs UKF

`slam_nav.launch.py localization_filter:=<ekf|ukf>` (default `ekf`). This is the
`robot_localization` filter that fuses wheel odom (`/odom`) + IMU gyro (`/imu`)
into the `odom -> base_link` TF — it's the *only* thing publishing that TF (the
Gazebo drive plugin's own TF is routed off `/tf`, see `_common.localization_filter_node`),
so it's always on, not a toggle. Both filters share the exact same fusion config
(`config/ekf.yaml` / `config/ukf.yaml` — same `odom0_config`/`imu0_config`),
so `ukf.yaml` only adds the UKF-specific sigma-point tuning (`alpha`/`kappa`/`beta`).

- **EKF** — linearizes the motion/measurement model around the current estimate
  (first-order Taylor expansion) each step. Cheaper; the standard choice, and
  usually fine for this robot's near-linear diff-drive dynamics at low speed.
- **UKF** — propagates a small set of deterministically-chosen "sigma points"
  through the *actual* nonlinear model instead of linearizing it, then
  reconstructs the mean/covariance from the transformed points. More accurate
  through sharp turns (where the linearization error EKF accepts is largest), at
  a small extra CPU cost from the sigma-point sampling.

RViz: `slam_explore.rviz` has "Wheel Odom (raw)" (`/odom`, disabled by default)
and "Fused Odom (EKF/UKF)" (`/odometry/filtered`, enabled, with its position
covariance ellipse on) — toggle the raw one on to see the filter's correction
visually, or watch the fused ellipse alone to see EKF/UKF confidence over time.

Compare numerically with `benchmark.py mode:=accuracy` (drift-only, no setup
needed; add `ground_truth_topic:=...` for absolute RMSE if a ground-truth pose
is bridged) — see §3's Benchmarking algorithms section for the report/chart flow.

**Ground-truth bridge (added 2026-09-10):** `gazebo_control.xacro` (diff, also
covers `mir100`/`husky` skins which include it), `gazebo_control_mecanum.xacro`,
and `gazebo_control_ackermann.xacro` all carry a `gz-sim-odometry-publisher-system`
plugin publishing the model's true simulated pose (world-frame, independent of
wheel encoders) on `/ground_truth` (`nav_msgs/Odometry`, ~27Hz), bridged in all
four `config/gz_bridge*.yaml` variants. Verified publishing on `drive_type:=diff`,
`mecanum`, and `ackermann` (headless, isolated `ROS_DOMAIN_ID`). This is what
`benchmark.py mode:=accuracy ground_truth_topic:=/ground_truth
ground_truth_type:=odometry` needs for real RMSE — previously no script bridged
this, so all past "accuracy" numbers in this repo were drift-only.

**Verified (2026-09-10):** ran 3 trials each of EKF vs UKF on `world_name:=cafe`,
`explore:=false`, driving an identical scripted pattern (4× [forward 1.4m, turn
90°] — a closed square, headless, isolated `ROS_DOMAIN_ID`) so both filters see
the exact same commanded motion. Averaged over 3 trials:

| Metric | EKF | UKF |
|---|---|---|
| RMSE position error | 0.217m | 0.167m |
| Max position error | 0.389m | 0.399m |
| Final yaw error | **0.0°** (all 3 trials) | **18.2°** |
| Final map→odom drift correction | 0.54m | 0.75m |

UKF edges out EKF on raw position RMSE, but its yaw estimate consistently
failed to recover after the square's four 90° turns (12.8–22.1° final heading
error across all 3 trials) while EKF's yaw returned to within measurement noise
of 0° every time. For a diff-drive robot, heading accuracy matters more than a
~0.05m RMSE difference (bad heading compounds into worse SLAM/Nav2 behavior
over time), so this backs `ekf` as the sensible default. Single 45s runs per
trial, cafe world only — not exhaustive, worth re-running before treating as
final.

---

## 4. Nav2 Stack

Nav2 is the ROS 2 navigation framework. It is a collection of nodes managed by **lifecycle managers**.

### Components

| Component | Role |
|---|---|
| **map_server** | Loads a saved map yaml and publishes it on `/map` |
| **AMCL** | Particle-filter localisation — figures out where the robot is on the loaded map using LiDAR |
| **planner_server** | Global path planner (NavFn/A*) — finds a route from start to goal |
| **controller_server** | Local controller (DWB/MPPI/RPP, see §7) — follows the global path while avoiding nearby obstacles |
| **behavior_server** | Recovery behaviours — spin, backup, wait when the robot gets stuck |
| **bt_navigator** | Behaviour Tree — orchestrates all the above components for a navigation goal |
| **velocity_smoother** | Smooths velocity commands to prevent jerky motion |
| **collision_monitor** | Emergency brake if an obstacle enters the safety zone |

### Launch Modes

- **`slam_nav.launch.py`** — primary single-robot entry. Toggle mapping vs localisation with `slam:=true|false` (see §3); Nav2 always comes up.
- **`bringup_launch.py`** — full stack (map_server + AMCL + navigation). Use for autonomous navigation with a saved map.
- **`navigation_launch.py`** — navigation stack only (no map_server). Use when SLAM is running separately.
- **`robot.launch.py`** — Gazebo + robot + Nav2 on a saved `map:=…` (nav-on-map path; good for drive-type demos).

---

## 5. Nav2 Plugin Naming — Humble vs Jazzy

> **This is a common gotcha when switching between ROS distros.**

Nav2 plugin names changed format between Humble and Jazzy:

| Plugin | Humble | Jazzy |
|---|---|---|
| Behaviors (Spin, BackUp…) | `nav2_behaviors/Spin` | `nav2_behaviors::Spin` |
| NavFn planner | `nav2_navfn_planner/NavfnPlanner` | `nav2_navfn_planner::NavfnPlanner` |
| Costmap layers | `nav2_costmap_2d::StaticLayer` | `nav2_costmap_2d::StaticLayer` |
| MPPI controller | `nav2_mppi_controller::MPPIController` | `nav2_mppi_controller::MPPIController` |

This project ships **two config files** and auto-selects at launch via `$ROS_DISTRO`:
- `config/nav2_params.yaml` — Humble (default)
- `config/nav2_params_jazzy.yaml` — Jazzy

The launch files contain:
```python
_NAV2_PARAMS = 'nav2_params_jazzy.yaml' if ROS_DISTRO == 'jazzy' else 'nav2_params.yaml'
```

---

## 6. Costmaps

Costmaps are grids that encode how dangerous each cell is.

- **Global costmap** — full map, used by the path planner. Uses the `/map` static layer + obstacle layer (live LiDAR).
- **Local costmap** — small rolling window around the robot, used by the controller to avoid close-range obstacles.

**Inflation layer** — expands obstacle cells outward by `inflation_radius` so the robot steers away from walls.

**Obstacle layer plugin** — both costmaps use `nav2_costmap_2d::VoxelLayer`, not the 2D-only `ObstacleLayer` (all `nav2_params*.yaml` / multirobot templates). Observation sources are listed unconditionally:

| Source | Topic | Active when |
|---|---|---|
| `scan` | `/scan` | Always (2D lidar, or projected from `/points` when `lidar_type:=3d`) |
| `points` | `/points` | `lidar_type:=3d` (empty otherwise — harmless) |
| `depth` | `/camera/depth/points` | `enable_rgbd:=true` / `slam_algo:=vslam` (empty otherwise) |

With the default 2D lidar, VoxelLayer behaves like ObstacleLayer (single-slice marking from `/scan`). With 3D lidar it marks a real voxel grid from `/points` so overhangs (shelves, tables) show up. Depth adds close-range front obstacles from the RGB-D cloud. `z_voxels` is capped at 16 — `voxel_grid` packs each column into a 16-bit mask, so more silently errors every cycle ("can only support up to 16 z values"); `z_resolution: 0.125` × `z_voxels: 16` = 2.0m, matching `max_obstacle_height`.

**OctoMap** — RTAB-Map (`slam_algo:=3d` or `vslam`) always projects its map to the 2D `/map` OccupancyGrid Nav2 uses; `octomap:=true` additionally sets `Grid/3D:=true` so `/octomap_binary`/`/octomap_full` (and `/octomap_occupied_space`) populate a real 3D voxel map for visualization — Nav2 itself still consumes `/map` + the VoxelLayer above, not the octomap directly.

---

## 7. Local Controllers — DWB vs MPPI vs RPP

`slam_nav.launch.py controller:=<dwb|mppi|rpp>` (Humble, diff-drive; ignored on
Jazzy which defaults to MPPI). All three are configured under
`controller_server → FollowPath`, in `nav2_params.yaml` / `nav2_params_mppi.yaml` /
`nav2_params_rpp.yaml` respectively — same costmaps, same max speed (0.15 m/s),
so a `benchmark.py mode:=nav` run across all three is apples-to-apples.

- **DWB** (`dwb_core::DWBLocalPlanner`, default) — trajectory rollout: samples a
  grid of (vx, vtheta) velocity pairs, forward-simulates each for `sim_time`, and
  scores them with a set of critics (`PathAlign`, `GoalDist`, `Oscillation`, ...).
- **MPPI** (`nav2_mppi_controller::MPPIController`, `controller:=mppi`) — **Model
  Predictive Path Integral**: samples thousands of random velocity trajectories in
  parallel each control cycle, scores them against the same kind of critics, and
  executes a cost-weighted average of the low-cost ones (not just the single best,
  unlike DWB). `visualize: true` in `nav2_params_mppi.yaml` publishes every sampled
  candidate rollout on `/trajectories` (MarkerArray, colored by cost) — add it as
  a MarkerArray display in RViz to actually watch the velocity-sample generation;
  it's wired into `slam_explore.rviz` already (disabled by default, enable when
  `controller:=mppi`).
- **Rotation shim / Graceful** (`controller:=rotation_shim`, `controller:=graceful`;
  `nav2_params_rotation_shim.yaml`, `nav2_params_graceful.yaml`) — shim rotates in place
  toward the path before handing over to RPP (fixes RPP's wide arcs on sharp first turns);
  graceful drives to a moving target pose with smooth curvature (Park & Kuipers).
  Humble, diff-drive only; selection + plugin names unit-tested, not yet benchmarked.
- **RPP** (`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`,
  `controller:=rpp`) — carrot-chasing pursuit controller: picks a lookahead point
  on the path and steers a circular arc toward it, regulating speed down on tight
  curvature/near obstacles. No sampling — cheapest of the three, but no explicit
  obstacle cost in the arc choice (relies on `use_collision_detection` instead).
  `use_cost_regulated_linear_velocity_scaling` is on (`cost_scaling_dist: 0.6`), so
  it also slows down automatically when the path runs near inflated cells — doorways,
  door jambs. DWB wedged against a door jamb in the hospital prebuilt-map patrol
  (start pose ended up inside inflation → every global plan failed); RPP with this
  scaling and straight-on door approaches passed through cleanly.

All three publish their selected path on `/local_plan` (Path display in
`slam_explore.rviz` and `localization.rviz`, "Local Plan"; the global planner's
path is the "Global Plan" display on `/plan`).

---

### 7.1 True MPC controller (`mpc_core.py` + `mpc_controller.py`, 2026-11-01)
Nav2 Humble ships MPPI (sampling-based) but no gradient/NLP MPC; the community plugins found are Jazzy-only
(`prox_mpc_controller`) or ROS 1 (CasADi/IPOPT theses). This repo has its own, with no new dependencies (SciPy SLSQP):
- **Model/problem:** unicycle `x+=dt(v cos th, v sin th, w)`, horizon 12 x 0.2 s. Cost: along-track + (lower) cross-track error to the global plan, heading, terminal, effort, smoothness, soft clearance; constraints: v/w bounds, acceleration limits (exact linear Jacobian), **hard clearance** `r_hard` (0.30 m) to the nearest `max_obstacles` points, with constant-velocity prediction for moving obstacles (`obstacle_tracker.py` JSON). Hard radius relaxes to what is achievable when already too close, so the NLP stays feasible. Failed/violating solves brake instead of driving.
- **Local-minimum fix (found by testing):** an obstacle dead ahead is a symmetric minimum where every start collapses to v=0 (heading has no effect at v=0). Warm start is tried first; if the plan squeezes an obstacle or stalls, left/right **S-curve starts at reference speed** are also solved and the cheapest valid one wins.
- **Node:** `mpc_controller.py` reads `/plan`, `/scan` (static points), `/obstacle_tracker/state`, works in the odom frame, publishes `cmd_vel_topic` (default `/cmd_vel_nav`). Launch with `controller:=mpc` (SLAM/VSLAM modes of `slam_nav.launch.py`): uses `nav2_navigation_global_tf.launch.py` with `controller_cmd_vel:=cmd_vel_nav_dwb_unused`, so controller_server (DWB params) still does FollowPath goal/progress checking while its velocity is discarded and the MPC node drives `/cmd_vel_nav`. AMCL/prebuilt-map runs fall back to DWB with a printed notice. **Launch description loads; not yet run in Gazebo.**
- **Verified offline:** 8 closed-loop tests (`test/test_mpc_core.py`: straight tracking, lateral recovery, static obstacle, crossing moving obstacle, scan-surface obstacle, infeasible start, limits, solve time) and a ROS smoke test with a fake robot (detours a scan obstacle, reaches goal, 0 solver failures, ~40 ms median solve on a quiet CPU, ~160 ms when the machine is at load 90). **Not yet run in Gazebo/Nav2.**
- **Gotcha:** `ros2 run` leaves the child python alive after SIGINT to the wrapper; stale controllers share `cmd_vel_nav` and fight (it invalidated two of my smoke runs). Kill by exact PID.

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

## 8. Waypoint Following

`scripts/waypoint_nav.py` uses Nav2's **FollowWaypoints** action:
1. You define a list of (x, y, yaw) poses.
2. The node sends all poses at once to the action server.
3. Nav2 navigates to each in sequence, reporting feedback after each one.

```bash
ros2 run rosnav_bot waypoint_nav.py
```

Edit `WAYPOINTS` at the top of the script to change the route.

---

## 9. Frontier Exploration

`scripts/frontier_explorer.py` implements autonomous map exploration:

1. Subscribe to `/map` (OccupancyGrid from SLAM).
2. Find **frontier cells** — free cells (value 0) adjacent to unknown cells (value -1) — via a pluggable `frontier_detector`: `wfd` (default, reachable-space flood fill), `classic` (full-grid scan), or `rrt` (sampling-based, see below).
3. Cluster frontiers using in-node connected-component labelling (no SciPy required).
4. Score clusters via a pluggable `frontier_scorer` (`utility` default: size/distance tradeoff, `weighted`, `nearest`, or the experimental `viewpoint`, §9.11) and pick the best as the next navigation goal (uses TF robot pose).
5. Send the goal to Nav2 via `NavigateToPose`.
6. Repeat until no frontiers remain.

The stages above are the repository-local step-through of the complete goal-selection
pipeline: frontier mask → reachability filter → clustering → safe goal placement → utility
scoring. The detector and scorer options below change individual stages without changing
the Nav2 handoff.

```bash
# Single command — SLAM + Nav2 + frontier explorer + auto-save
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true

# Sampling-based (RRT) frontier detector instead of the default wfd flood fill
ros2 launch rosnav_bot slam_nav.launch.py world_name:=maze explore:=true frontier_detector:=rrt
```

**`rrt` detector** — genuinely different discovery mechanism from `wfd`/`classic` (both of which flood-fill the full occupancy grid). Grows a random tree (RRT) through known-free space from the robot's pose; any sampled step that lands on a frontier cell becomes a cluster seed instead of being extended further. Seeds are flood-filled into full clusters using the exact same code as `wfd`/`classic`, so scoring, goal-safety pullback, and BT/Nav2 handoff are unchanged — only *how frontiers are found* differs. Cheaper than `wfd` on large maps (no full-grid connected-component scan), at the cost of being probabilistic — it can miss a frontier on a given poll cycle and pick it up on the next. Tunable via `rrt_iterations` (default 300) and `rrt_step_size` (default 0.5m). Verified in sim on `maze` (`slam_nav.launch.py`): drove multiple successful goal hops and grew the map from ~1.1k to ~38k free cells with no stalls.

Recent reliability fixes in `frontier_explorer.py`:
- Spurious-success guard: a Nav2 "succeeded" goal is not counted as visited (it goes down the failed/blacklist path) if it returned in <0.5 s, the robot is still > `success_max_dist` (1.5 m) from the goal, or the robot moved less than `min(min_progress_for_success, 0.5 × start→goal distance)` (default 0.3 m; 0 disables). Catches the frozen-controller-TF case where `NavigateToPose` reports "Reached the goal!" while the robot never left.
- Removed SciPy runtime dependency (frontier adjacency + clustering implemented with NumPy + BFS).
- Added configurable `base_frame` and `goal_frame` TF lookup (`map -> base_link` by default).
- Added `min_goal_distance` filter so very near centroids are skipped (prevents no-op goals).
- If TF is not ready yet, the node waits instead of using a fake `(0, 0)` position.
- Added `map_save_path` parameter so completed exploration auto-saves map via `map_saver_cli`.
- Auto-save passes `map_saver_cli -t <map_topic>` so multi-SLAM (`/map_merged`) and scan-fusion (`/map_fused`) maps save correctly — not only `/map`.

**Exploration boundary + session resume (2026-08-24)** — added after surveying
`suchetanrs/roadmap-explorer` for ideas (concepts only, no code copied; see
`~/inspiration/roadmap-explorer` and the `project_exploration_inspiration` memory):
- `exploration_boundary` param: flat `"x1,y1,x2,y2,..."` polygon (map frame) via
  `slam_nav.launch.py`'s `exploration_boundary:=` arg. Frontier goals outside the polygon
  are rejected before scoring (ray-casting point-in-polygon test, `_in_boundary()`). Empty
  (default) = unbounded, unchanged behavior. **rclpy gotcha hit while wiring this up**: an
  *empty* `double_array` parameter — as either the node's own declared default or a launch
  override — can't be type-inferred and raises `InvalidParameterTypeException` (collapses to
  `BYTE_ARRAY` instead). Fixed by declaring a non-empty `[0.0, 0.0]` default (which
  `_parse_boundary()` already treats as "disabled", needing ≥3 points) and only including the
  `exploration_boundary` key in the launch `parameters=[...]` dict when a real boundary was
  configured, otherwise omitting it entirely so the node's own default applies.
- Session checkpoint (`_save_session_checkpoint`/`_load_session`): the visited-frontier list
  is written as JSON to `<map_prefix>_session.json` every 10 goals and on finish (same cadence
  as the existing progressive map autosave — this file is written by default whenever
  `map_prefix` resolves, same as the map itself already was). `resume_session:=true` loads it
  at startup instead of starting fresh — useful for continuing exploration after a restart
  without re-walking already-covered ground. Doesn't persist `_failed_frontiers` (time-based
  cooldown state isn't meaningful across a restart).
- Both features + `_parse_boundary`/`_in_boundary`/session save-load are covered by
  `test/test_frontier_explorer.py` (pytest, wired via `ament_add_pytest_test` — `colcon test
  --packages-select rosnav_bot`). First real Python test coverage in this package.
- **`_save_session_checkpoint()` bug**: it was defined but never actually called from
  `_explore()`/`_finish_exploration()` on first pass — the unit test only exercised the method
  directly, so it passed despite the dead wiring. Caught by a live headless run deliberately
  run long enough to cross the `iteration % 10 == 0` threshold (checkpoint file only appears
  every 10 goals or on finish). Fixed by adding the missing call sites. Both save and resume
  verified live afterward (`resume_session:=true` logged `Resumed session from ...: N
  previously-visited frontier(s) loaded.`).

**FOV-aware information gain (2026-08-24, `info_gain_mode:=fov`)** — a second idea adapted
from roadmap-explorer's `CountBasedGain` plugin (own implementation, not copied). Default
stays `info_gain_mode:=ring` (unchanged fixed-radius unknown-cell count around the whole
cluster) so the recorded `explorer:=` backend comparison numbers in this section stay valid.
`fov` mode (`_info_gain_fov_cast()`) instead casts a depth/angle-limited sensor cone
(`info_gain_fov` radians wide, default ~60°; `info_gain_max_depth` meters, default 2.0) from
the candidate goal cell along the heading the robot would actually approach from (robot→goal),
stopping each ray at the first occupied cell (occlusion) — a more physically grounded estimate
of what a camera/lidar would reveal from that vantage point than an omnidirectional ring,
particularly useful with `frontier_scorer:=weighted` (the only scorer that uses `info_gain`
directly in its score formula). Verified live (`house.world`, `frontier_scorer:=weighted
info_gain_mode:=fov`): non-zero `info=0.85m²`/`info=0.59m²` values correctly feeding the
weighted score, no crashes, normal exploration progress. Covered by 4 pytest cases (forward
cell counted, behind-heading cell excluded, occlusion blocks a ray, heading direction respected).

### Exploration backend choice (`explorer:=`)

`slam_nav.launch.py` can run one of 4 exploration backends via `explorer:=` (`_common.py`
`resolve_explorer`/`explorer_nodes`): `builtin` (rosnav's own `frontier_explorer.py`
above), `explore_lite` (m-explore-ros2), `frontier` (frontier_exploration_ros2, MRTSP),
`rrt` (rrt_explore). **Default is `explore_lite`** (changed 2026-08-23 from `builtin`).

Headless single-robot comparison on `house.world` (2026-08-23, `explorer:=<backend>`,
identical spawn point) — **note: `frontier` and `rrt`'s rows below are historical; both had
real bugs found and fixed on 2026-08-25/26, see the writeup further down this section**:

| backend | coverage | outcome |
|---|---|---|
| `builtin` | 58% | robot got wedged on a recovery-behavior collision loop (`Pose Goes Off Grid` on both `backup` and `spin`); needed a manual map save + kill |
| **`explore_lite`** | 22% (house), 36.5% (office) | **finished cleanly on its own both times, no intervention** |
| `frontier` (MRTSP) | 29% | got stuck retrying an unreachable frontier cluster indefinitely — **fixed 2026-08-26** by enabling upstream's frontier suppression (was off by default) |
| `rrt` (rrt_explore) | 0% | **did not run at all in single-robot mode** at the time — **two real bugs found and fixed 2026-08-26** (missing enable-trigger, wrong action-client namespace); now completes real navigation goals |

`explore_lite` was picked as the default because it's the only backend that reliably
finishes an unattended/headless run — it explores less per run than `builtin`, but doesn't
require a human to notice and rescue a wedged robot. `multi_robot.launch.py`'s `explorer:=`
default is unchanged (`builtin`) since this comparison only covered single-robot mode.

**No backend wins on every world.** On `warehouse.world`, `explore_lite` used to hit a
different failure mode than on house/office: it picked a frontier within `nav2_params.yaml`'s
`xy_goal_tolerance` (0.25m) of the robot, `controller_server` declared the goal reached
instantly with zero actual movement, and it looped on an equally-close next goal forever
(1480+ iterations, 0% progress). `builtin` on the same world got to 46.3% before wedging near
a shelf — better there at the time. If a new world stalls immediately under the default
`explore_lite`, try `explorer:=builtin` before assuming the world itself is broken.

**`explore_lite` warehouse.world 0% bug FIXED (2026-08-25/26).** Root cause: `explore.cpp`
(vendored locally at `src/explore_lite/`, not apt-installed — patchable) picked the
lowest-cost frontier's *centroid* with no floor on distance from the robot; at cold start the
only frontier in a tight aisle mouth can have a centroid inside `xy_goal_tolerance`. Fix:
when the centroid is too close, retarget to the nearest point *on that same frontier's own
observed boundary* that clears a new `min_goal_distance` param (0.4m,
`config/explore_lite.yaml`) — not the farthest point (an earlier attempt at this fix, which
regressed `house.world` by sometimes targeting an unreachable far point across a wall; see
`EXPLORATION_TESTING_NOTES.md`, repo-local, not pushed, for the full story). Verified live:
`warehouse.world` coverage 0% → 45.3% (real, sustained exploration, no intervention needed);
`house.world` 120s `benchmark.py mode:=accuracy`+`mode:=slam` re-run vs `builtin`: final drift
0.712m (regressed) → **0.216m** (fixed, vs builtin's 0.335m), yaw drift 115.6° → **21.2°** (vs
builtin's 98.2°) — `explore_lite` is the lower-drift backend again, matching the original
2026-08-23 relationship. `builtin` also improved this session: a local-minimum watchdog
(`frontier_explorer.py`, `local_minimum_*` params) cancels a goal that's making no
translation/map-growth progress well before the old 60s hard timeout, cutting its house.world
drift from 1.098m → 0.335m.

**`frontier` (MRTSP) warehouse stall FIXED (2026-08-26).** Root cause matched the earlier
theory exactly: `frontier_suppression_enabled` defaults to `false` upstream, so a genuinely
unreachable goal gets retried forever (`controller_server`: `Failed to make progress` on the
identical goal, position frozen). Fix: enabled suppression in
`config/frontier_exploration.yaml` with upstream's own suggested thresholds
(`frontier_suppression_attempt_threshold: 3`, `frontier_suppression_no_progress_timeout_s:
20.0`, `frontier_suppression_timeout_s: 90.0`). Verified live: 36.7% (stalled, unsuppressed)
→ 39.5% (sustained, zero stall repeats, suppressed) on `warehouse.world`. This is now the
live default config, not an opt-in flag.

**`rrt` (rrt_explore) went from 0%-forever to actually working (2026-08-26)** — two real bugs
found and fixed, on top of the pre-existing synthetic-namespace workaround:
1. Nothing ever published the `std_msgs/Bool{data:true}` trigger `rrt.cpp`'s
   `enable_exploration_callback()` requires before it will even start its exploration timer
   — the node was alive but permanently idle regardless of `/map` availability (which, contra
   the old theory, actually was publishing fine at 1Hz the whole time). Fixed with a one-shot
   `ros2 topic pub /robot1/rrt/enable ...` in `slam_nav.launch.py`, ~3s after the rrt node
   starts.
2. Even once enabled, no goal ever reached Nav2: `rrt.cpp` hardcoded its `NavigateToPose`
   action client to the bare name `"navigate_to_pose"`, which resolves relative to the node's
   own (synthetic `robot1`) namespace — `bt_navigator` in single-robot mode only serves the
   unnamespaced `/navigate_to_pose`. A launch-level `remappings=[...]` was tried first and
   confirmed **not** to work for this action name (verified via `ros2 action info` even with
   the remap correctly applied at the CLI level) — fixed properly by patching `rrt.cpp`
   (vendored at `~/rosnav_sources/rrt-explore/`) to read the action name from a new
   `nav_to_pose_action_name` parameter instead of a hardcoded string.
   Verified end-to-end: `bt_navigator: Begin navigating...` → `controller_server: Received a
   goal` → `Reached the goal!` / `Goal succeeded` — the first fully-successful navigation
   cycle ever recorded for this backend here. Coverage reached 28.9% on `warehouse.world`.

Still not production-ready: an intermittent SIGSEGV was observed once (not reproduced on a
retry, not root-caused), and it stopped picking new goals after its first success in one run
(not diagnosed). Full writeup: `EXPLORATION_TESTING_NOTES.md` (repo-local, not pushed).

---

### 9.9 Measuring coverage correctly, and three early-stop fixes (2026-11-18)

**The old coverage number was wrong.** `benchmark.py` `final_coverage_pct` (and the `explored=` figure in the explorer's `/map` log line) is `(free + occupied) / all cells of the current map`. That denominator is the map's bounding box: it grows while the robot explores and includes padding outside the walls, so the figure is not comparable between runs and 100% is unreachable. On maze the same maps score 26-55% "true" against 8-47% "map-box".

**True coverage** = free area / the world's explorable area (maze: 323.3 m², from `nav_explore_eval truth-from-world`, which counts only space reachable from the spawn). Set `explorable_area_m2` on `benchmark.py` (adds `coverage_true_pct` to the report and the timeline) or on `frontier_explorer.py` (adds ` true=NN.N%` to the log line); `benchmark_explore_trials.sh` takes `EXPLORABLE_AREA_M2`. Scoring a saved map against ground truth uses the exact spawn transform (map frame = spawn pose, yaw from the seed), not an alignment search, which gave wrong answers on partial maps.

**Loader bug found on the way:** `nav_explore_eval` read Nav2 `map_saver` output (unknown = grey 205, `free_thresh: 0.25`) as *free*, inflating coverage by about 2x. Fixed in `mapio.load_yaml_map` (65f2980).

**Three explorer early stops, all in `frontier_explorer.py`:**

| Symptom | Cause | Fix |
|---|---|---|
| builtin quit at 8% after a sim stall | every frontier near spawn was failure-blacklisted during a scan outage, then "no usable frontier" = complete | `_forgive_failures()`: clear the failure blacklist and retry, up to 3 rounds, before declaring completion |
| goals cancelled while the robot was turning | the 20 s "no map-growth/translation progress" check ignored rotation | turning more than 0.35 rad counts as progress (`_robot_yaw`); falls back to the old rule without a yaw |
| builtin quit at 55% with 2 frontiers left | wide but genuine openings were hard-rejected as "suspicious" (size/clearance >= 6) | `_relax_suspicious()`: double the hard ratio, up to 3 times, before declaring completion |

**Benchmark harness changes** (`benchmark_explore_trials.sh`): a trial ending under `MIN_FREE_CELLS` (default 4000, so the robot never moved) is renamed `<tag>_invalid<N>` and retried (`MAX_RETRIES`, default 2); the load guard now also pauses *between* trials (`PAUSE_LOAD`, default 8; never mid-trial, because the duration is wall-clock).

**Results so far (maze, true coverage, noisy: shared machine at load 20-35):** builtin 900 s, older code: 55% (stopped early, 2 frontiers left); builtin 900 s, with the fixes: 30%; builtin 400 s: 31% and 28%. The 30% run plateaued from 240 s on with Nav2 repeatedly aborting goals (`Resulting plan has 0 poses`, `Controller patience exceeded`, 322 aborts) and **no** `Transform data too old` lines, so this looks like a controller-side failure, not the old TF freeze. Not yet explained; needs a live run with `nav2_doctor` attached. The four-backend comparison (builtin / explore_lite / frontier / rrt, 3 seeds, 400 s) was still running when this was written; do not quote 180 s numbers as a ranking (two of eight trials were invalid).

### 9.10 "Resulting plan has 0 poses": what DWB does (2026-11-18, from `dwb_local_planner.cpp`, Nav2 Humble 1.1.x)

Both messages come from DWB's `transformGlobalPlan`, not from the planner:

- **`Received plan with zero length`**: `global_plan_` is empty when a control cycle starts.
- **`Resulting plan has 0 poses in it.`**: no plan pose among the first `prune_distance` (default 2.0 m, integrated along the path) lies within `min(local costmap half-size, prune_distance)` of the robot's pose (our 5 m window gives 2.5 m, so the limit is 2.0 m).
- **Self-inflicted wipe:** with `prune_plan: true` (default) DWB erases the already-passed part of `global_plan_` every cycle (`erase(begin, transformation_begin)`). When no pose matched, `transformation_begin` is `end()`, so the **whole plan is erased**, and every later cycle until the next plan reports "zero length". This is why the two messages appear in similar numbers (1282 vs 1368 in the 900 s run).

So an empty plan is the symptom of a **plan whose start is more than ~2 m from where the controller thinks the robot is** (in the plan's `map` frame). Our diagnosis run (domain 171, 230 s) shows it begins abruptly, within 1 ms of a new path ("Passing new path to controller", every 0.55 s), after several goals had worked; TF was live and `nav2_doctor` healthy, so it is not the old TF freeze. Candidate causes, not yet separated: (1) `map->odom` shifted by more than ~2 m between planning and control (SLAM correction), (2) a plan computed from a stale robot pose while the planner runs at 1.4-4 Hz under load, (3) the robot pose in the plan frame differs from the planner's start (frame or stamp mismatch).

**Cause found and fixed (live probe, maze, 2026-11-18).** `plan_probe.py` showed that after a few minutes every `/plan` starts at the *same* pose (`plan0` constant at (-0.12,-0.74)) while the robot drives from x=-1.9 to -2.9: **planner_server's view of the robot pose freezes**, the same family as the controller_server freeze of 2026-11-01, but in the one process our fix left alone. Its global costmap obstacle layer still read `/scan` (a tf2 MessageFilter in the map frame). Dropping that source (`global_scan:=false`, now the default in `slam_nav.launch.py`; `_common.global_drop_scan_patch`) gave **0 bad plans of 472, max start distance 0.03 m, 138 distinct `plan0` positions, 0 "0 poses" lines** (before: 168 of 316 bad). Obstacles still reach the planner through the local costmap and the static map. Not yet in `multi_robot.launch.py`, and one 6-minute run is the only verification.

**To settle it (the earlier plan)** run `local/bench/plan_probe.py` beside a live maze trial: it prints `dist(robot, plan[0])` for every `/plan`. All values below 2 m would rule out (1)-(3) and point at the controller; values above 2 m identify which plans are pruned. Cheap mitigations to try after that: `prune_plan: false` (avoids the wipe), a larger `prune_distance`, or `transform_tolerance`.

### 9.11 Viewpoint scorer (experimental)

`frontier_scorer:=viewpoint` (`scripts/viewpoint_planner.py`) chooses among the usable frontiers in three steps: ray-cast from each candidate to find the unknown cells the lidar would see (walls block the view); greedily keep a few candidates that cover different unknown space; order them so that much area is revealed early on a short drive, and go to the first.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true frontier_scorer:=viewpoint \
  gs_keepout_mask:=$PWD/src/rosnav_bot/maps/zones_hospital_keepout.yaml
python3 src/rosnav_bot/scripts/bench_viewpoint_offline.py     # offline comparison, no ROS
```

| Launch argument | Default | Effect |
|---|---|---|
| `viewpoint_max_candidates` | 80 | frontiers compared, largest first |
| `viewpoint_min_new_m2` | 0.2 | ignore goals that would reveal less |
| `stuck_zone_radius` | 0 (off) | hold back goals near where the robot got stuck; back up further on repeats |
| `revisit_avoid_radius` | 0 (off) | prefer goals away from places already visited |
| `plateau_stop_s` | 0 (off) | stop exploring when mapped area stops growing for this long; skipped while any stuck event or failed goal (fail count / blacklist) happened inside the window (stuck stretches look like plateaus; replayed on the 2026-12-06 night logs: with this rule use a window of 450 s or more, 0 m2 lost in all 4 long runs, 300 s still lost up to 25 m2); unit-tested, not yet run in a sim |
| `blacklist_expiry_s` | 0 (off) | let blacklisted goals be tried again after this long |

**Stall, repeat-failure and finish controls (`frontier_explorer.py` node parameters; read from code, not yet measured in a sim):**

| Parameter | Default | Effect |
|---|---|---|
| `failed_frontier_growth` | 0.5 (0 = off) | a failure within the radius of an already-failed spot adds this many metres to that spot's suppression radius (capped at `failed_frontier_max_radius`), refreshes its cooldown and counts the repeat, instead of adding a new entry |
| `nav_progress_min_delta_m` | 0.15 | Nav2 `distance_remaining` must improve by at least this much to count as progress; smaller gains are tracked but do not reset the stall clock |
| `nav_stall_timeout_s` | 30.0 (0 = off) | cancel the current goal (counted as a failure) when `distance_remaining` has not improved by the delta above for this long |
| `goal_switch_margin` | 0.15 (0 = off) | keep the current goal (a frontier within 0.5 m of it) unless a rival beats its score by more than `margin * abs(score)`; stops flip-flopping between near-equal frontiers |
| `post_goal_settle_s` | 0.0 (off) | after a goal is reached, hold new goals for this long so the map and costmap catch up |
| `fall_signal_topic` | `''` (off) | `std_msgs/Bool` topic meaning "robot has fallen"; empty disables the whole fall handler |
| `fall_recover_s` | 5.0 | goals stay held until the signal has been False this long; a flicker back to True restarts the timer |
| `fall_give_up_s` | 120.0 (0 = never) | if the signal stays True this long, exploration finishes with `_finish_reason` `robot_fallen` |

Fall behaviour (`_fall_cb`, `_handle_fall`): on True with a goal active the goal is cancelled and a `fall` event is logged; the cancel never counts toward retries, the blacklist or the failed-frontier radius. New goals are held while the signal is True and for `fall_recover_s` after it clears; on recovery a `resume` event is logged. Giving up after `fall_give_up_s` ends with `_finish_reason` `robot_fallen`. We define no thresholds: the Bool publisher must come from outside, nothing publishes it yet, and this has not been run in a sim (read from the code only).

`walker_speed_cap.py` (provisional, not applied anywhere): reads a command-ladder CSV and recommends the lowest command that reached its goal with no falls, never at or below a command that stalled (mean actual speed under 0.06 m/s). Command is not speed. On the Go2 Gazebo ladder (3 trials per cell) command 0.1 stalls, 0.2 reached 3 of 3 with no falls (actual about 0.39 m/s), and 0.3, 0.4 and 0.5 each had 1 fall of 3; a separate 10-trial run at command 0.4 fell 8 of 10. Three trials per cell is too thin to call 0.2 safe. The snippet it writes is `config/nav2_walker_speed_cap_provisional.yaml` (0.2, not loaded by any launch file).

Fall detection limits: the Go2 stack (quadruped-dog-rl) exposes no tilt or rate data, so a pre-fall detector is not yet supportable. A base-height check can only be a weak warning: healthy runs sit at 0.257-0.266 m while falls occur at 0.20-0.26 m, so the ranges overlap.

`_finish_reason` records why exploration ended: `no_frontiers` (none left or none reachable), `plateau` (`plateau_stop_s` rule) or `all_suppressed` (frontiers remain but every one is suppressed by past failures). On shutdown the node publishes it once on the latched (transient-local, reliable, depth 1) topic `exploration_status` (`std_msgs/String`, JSON), e.g. `{"reason": "no_frontiers", "coverage": 0.93, "free_area_m2": 210.4, "goals_reached": 31, "elapsed_s": 842.0}`. `coverage` is `null` unless `explorable_area_m2` is set; `reason` is `unknown` if the node stopped before finishing. Read it with `ros2 topic echo /exploration_status --once` (late joiners still get it).

**Offline** (ideal lidar and driving, no Nav2, 20 candidates; 7 worlds, 8 random starts each, target 90% coverage): `viewpoint` reached the target in 46 of 56 runs, a simplified copy of the `utility` rule in 37. On the 23 starts where every tested variant reached it, goal count was the same (3.9) and distance 23.1 m against 30.1 m.

**Gazebo, hospital world with keep-out zones, DWB, 20 candidates** (single runs on 2026-12-06, not a controlled comparison):

| Run time | Mapped free area | Note |
|---|---|---|
| 53 min | 336 m² | stopped after 8 minutes with little new area |
| 2 h 53 min | 363 m² (89% of the 407 m² connected to the start) | explorer reported complete; 105 of 212 goals cancelled as stuck; an external script nudged the robot 18 times |

Open problems: getting stuck near walls while driving, long trips late in a run for very little new area, and large run-to-run variation. The stuck and revisit options have not been shown to help. The 80-candidate default has no completed comparison run yet.

---

## 10. Multi-Robot Navigation + Map Sharing

`launch/multi_robot.launch.py` runs N robots simultaneously with a **scalable** design.

### Architecture — SLAM + Frontier mode (`explore:=true`, default)
```
SLAM Toolbox ─── /robot1/scan ──► /map (shared, progressive)
                                     │
                  ┌──────────────────┴────────────────┐
               robot1/                             robot2/
               (SLAM provides map→odom TF)         amcl (localises on /map)
               planner / controller / bt_nav       planner / controller / bt_nav
               frontier_explorer                   frontier_explorer
```

### Architecture — Pre-built map mode (`explore:=false`)
```
map_server ──► /map (shared, static)
                │
     ┌──────────┴──────────┐
  robot1/               robot2/
  amcl                  amcl
  planner               planner
  controller            controller
```

### Architecture — Multi-SLAM mode (`explore:=true`, `slam_mode:=multi`)
Experimental. Every robot runs its own namespaced `slam_toolbox` (`/{ns}/map`).
`map_merge_known.py` stitches those grids into `/map_merged` using **known spawn
offsets** (not unknown-pose map matching). Nav2 + `frontier_coordinator` consume
`/map_merged`. There is no shared `/map` topic in this mode.

Independent `slam_toolbox` instances drift apart over a long run, so trusting the
static spawn offset for the whole run eventually ghosts/doubles-up overlapping
regions of `/map_merged`. `collab_loop_closure.py` (default on, `collab_loop_closure:=false`
to disable) corrects this: for every robot pair with overlapping map bounding
boxes, it brute-force searches a small (dx, dy, dtheta) window and scores each
candidate by occupied-cell agreement between the two grids — the same family of
algorithm Cartographer uses for loop closure, applied natively to the
`OccupancyGrid`s `slam_toolbox` already publishes. Accepted corrections (enough
overlap + high enough match ratio) are EMA-smoothed and published as JSON on
`/collab/poses`; `map_merge_known` prefers those over its static `init_poses_json`
once available. robot1 is always the fixed global reference, never corrected.

This is a lightweight, 2D-native equivalent of the idea behind two open-source
collaborative-SLAM frameworks — [Swarm-SLAM](https://github.com/MISTLab/Swarm-SLAM)'s
sparse inter-robot loop closure and [Multi-Robot-Graph-SLAM](https://github.com/aserbremen/Multi-Robot-Graph-SLAM)'s
graph sharing between per-robot SLAM instances — not a vendored port of either:
both are 3D point-cloud/PCL/GICP pipelines built for Velodyne-class lidars. With
`slam_mode:=multi` + default `slam_algo:=2d`, each robot still runs `slam_toolbox` on
2D `LaserScan` — and when `lidar_type:=3d`, that scan is the projected `/scan` from
`pointcloud_to_scan`, not the raw cloud. For true 3D multi-SLAM use
`slam_mode:=multi lidar_type:=3d slam_algo:=3d` (per-robot RTAB-Map on `/points`).

```
robot1 slam_toolbox ──► /robot1/map ─┬────────────────────────────┐
robot2 slam_toolbox ──► /robot2/map ─┼─► collab_loop_closure ─►/collab/poses
robotN slam_toolbox ──► /robotN/map ─┘         │                   │
                                                ▼                   ▼
                                          map_merge_known ──► /map_merged
                                                │
                                                ▼
                               Nav2 + frontier_coordinator
```

```bash
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi
# Disable inter-robot loop closure, static known-pose merge only:
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi collab_loop_closure:=false
# Save the merged map (frontier auto-save already uses -t /map_merged):
ros2 run nav2_map_server map_saver_cli -t /map_merged -f src/rosnav_bot/maps/map_hospital
ros2 run rosnav_bot fleet_manager.py savemap src/rosnav_bot/maps/map_hospital
```

### Scalability — adding more robots
No file editing needed. The fleet is generated from `robot_count` + `robot_layout`
(`line`/`grid`/`circle`), or from an exact `robots_json` list for custom poses.
Spawn validation (on by default) relocates any robot whose generated/given pose
falls inside a wall, other robot, or outside a `zone_*` spawn area.

```bash
ros2 launch rosnav_bot multi_robot.launch.py robot_count:=4 robot_layout:=grid
ros2 launch rosnav_bot multi_robot.launch.py \
  robots_json:='[{"name":"robot1","x":-2,"y":-1},{"name":"robot2","x":-0.8,"y":-1}]'
```

Nav2 params for `drive_type:=diff` (default) come from a single hand-tuned
**template file** (`nav2_multirobot_params.yaml`) — the placeholder `ROBOT_NS` is
substituted at launch time. For `drive_type:=mecanum`/`ackermann` there is no
separate fleet-tuned template; instead the same single-robot
`nav2_params_mecanum.yaml`/`nav2_params_ackermann.yaml` used by
`slam_nav.launch.py` is namespaced programmatically at launch time (see
"Fleet-wide drive type" below) — one source of truth per drive type, either way.

### TF frame naming (critical for multi-robot)
Each robot uses `frame_prefix: <ns>/` in its RSP, so TF frames are unique:
- `robot1/base_link`, `robot1/odom`, `robot1/laser_frame`
- `robot2/base_link`, `robot2/odom`, `robot2/laser_frame`

Nav2 params (`amcl.base_frame_id`, `bt_navigator.robot_base_frame`, etc.) must
match these prefixed names. For `drive_type:=diff` the hand-tuned template file
handles this; for `mecanum`/`ackermann`, `_common.namespace_nav2_params()`
rewrites the single-robot params dict at launch time instead (same rule: prefix
frame names with `<ns>/`, leave the shared `map` frame alone, absolute per-robot
topics get `/<ns>` inserted).

```bash
# SLAM + frontier exploration in cafe (default)
ros2 launch rosnav_bot multi_robot.launch.py

# Pre-built map mode
ros2 launch rosnav_bot multi_robot.launch.py explore:=false

# Different world
ros2 launch rosnav_bot multi_robot.launch.py world:=obstacles explore:=false

# Send goal to robot1
ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.0, y: 1.0}}}}"

# Send goal to robot2
ros2 action send_goal /robot2/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -1.0, y: 2.0}}}}"
```

### Key files
| File | Role |
|---|---|
| `launch/multi_robot.launch.py` | Main launch — `robot_count`/`robot_layout`/`robots_json` scale the fleet, no editing needed |
| `launch/_common.py` | Shared helper module (also used by `slam_nav.launch.py`): world resolution, Gazebo/RSP/laser-filter builders, nav2 params filename selection, and `namespace_nav2_params()` for fleet-wide drive types |
| `config/nav2_multirobot_params.yaml` / `_jazzy.yaml` | Hand-tuned diff-drive fleet template (ROBOT_NS placeholder) |
| `config/nav2_params_mecanum.yaml`, `nav2_params_ackermann.yaml`, etc. | Single-robot params, reused + auto-namespaced for `drive_type:=mecanum`/`ackermann` fleets |
| `config/mapper_params_multirobot.yaml` | SLAM params for robot1 in explore mode |

### Fleet-wide drive type
`drive_type`/`controller` — the same choice single-robot mode offers (§18, §18b) — apply to the whole fleet:
```bash
ros2 launch rosnav_bot multi_robot.launch.py drive_type:=mecanum
ros2 launch rosnav_bot multi_robot.launch.py drive_type:=ackermann
```
`diff` (default) is unchanged — it still uses the hand-tuned `nav2_multirobot_params.yaml`.
`mecanum`/`ackermann` have no hand-tuned fleet template, so `_make_robot_params()`
in `multi_robot.launch.py` detects that the selected file has no literal `ROBOT_NS`
placeholder and falls back to `_common.namespace_nav2_params()`, which rewrites
frame IDs/topics on the loaded dict and drops nodes that aren't part of the
per-robot fleet bringup (`map_server`, `docking_server`, `loopback_simulator`).
Footprint/controller tuning (`robot_radius`, inflation, critics, …) is whatever
the single-robot file already has — not re-tuned for tighter fleet spacing the
way the diff-drive template was, so treat those as a starting point.

### Bugs fixed
- `rsp.launch.py` now declares and passes `frame_prefix` to RSP → TF frames are correctly namespaced per robot (was causing robot not visible in Gazebo)
- Costmap local layer changed from `voxel_layer` (3D only) to `obstacle_layer` for 2D LaserScan
- AMCL per-robot added (was missing from `navigation_launch.py` which does not include AMCL)
- All frame IDs prefixed with robot namespace (was causing TF conflicts between robots)
- Gazebo plugin topics are namespaced per robot, so odom/scan/camera data no longer collapses onto shared root topics
- `robot_state_publisher` remaps `tf` and `tf_static` into each robot namespace, which avoids cross-robot static TF collisions

---

## 11. Fleet Management Stack

The optional fleet-management layer is enabled with:

```bash
ros2 launch rosnav_bot multi_robot.launch.py fleet_mgmt:=true
```

It starts five cooperating nodes:

| Node | Role |
|---|---|
| `mission_server.py` | Accepts high-level per-robot missions and drives Nav2 actions |
| `task_allocator.py` | Assigns pending tasks to idle robots using Hungarian matching |
| `fleet_health.py` | Publishes fleet health telemetry to `/fleet/health` |
| `priority_collision_avoidance.py` | Makes lower-priority robots yield in predicted close conflicts |
| `deadlock_recovery.py` | Detects robots stuck mid-mission and triggers recovery maneuvers |

### Mission Server

`mission_server.py` sits above Nav2. Clients publish JSON to `/mission/execute`, and the server converts it into `NavigateToPose` goals.

Supported mission types:
- `goto`
- `sequence`
- `patrol`

Important behavior:
- Mission execution is concurrent per robot, not single-global.
- State is published on `/mission/state` as one message per robot.
- Each state message includes robot namespace, mission type, waypoint progress, and current target pose.

### Task Allocation

`task_allocator.py` keeps a shared task queue and watches `/mission/state` plus per-robot odometry.

Allocation flow:
1. Detect idle robots.
2. Build a robot-task distance matrix.
3. Solve the optimal assignment using the Hungarian algorithm.
4. Publish per-robot `goto` missions to `/mission/execute`.

Task lifecycle:
- `pending`
- `assigned`
- `done`
- `failed`

If a mission is cancelled, the task returns to `pending`.
If a mission fails, the task is retried up to the configured retry limit.

### Collision Avoidance vs CBS

Two coordination styles exist side by side.

**Reactive (fleet default):**
- independent Nav2 planners per robot
- a shared global map
- priority-based yielding for near conflicts
- deadlock recovery when a robot stops making progress

**Centralized MAPF (offline, conflict-free by construction):**
- `scripts/cbs_planner.py` — ROS node: CBS on a downsampled `/map`, paths sent to each robot's `navigate_through_poses`.
- `scripts/mapf_compare.py` — standalone benchmark of independent A\*, prioritized planning (PP), CBS and ECBS (w=1.5) on a 4-connected grid; writes charts/GIF to `images/mapf/`.
- `scripts/mapf_gazebo.py` + `launch/mapf_gazebo.launch.py` — generates a Gazebo grid world (colour-coded start tile / goal tile+post per robot) and runs the plan on 16 lightweight diff-drive robots with a lock-step follower (no Nav2, no sensors). Start/goal cells are always distinct and free; the solver forbids two robots sharing a cell or swapping.
- `nav:=true` runs Nav2 (NavFn A\* + RPP, static map, ground-truth TF, no lidar) on robot1 only, using the generated `maps/map_mapf_grid.yaml`; verified reaching a goal. Multi-robot Nav2 with lidar is not built.

Benchmark (24–32² grid, 12% obstacles, 5 seeds, 10 s CBS cap): PP and ECBS solved 100% up to 16 robots (PP ≈ 4–5% costlier than the independent lower bound at 12+ robots, ECBS ≈ 1–2%); optimal CBS solved 60% at 12 and 16 robots and took 4–6 s on average vs 0.1–0.25 s for ECBS/PP.

The reactive path is not globally optimal; the centralized MAPF path is conflict-free up front but not wired into the fleet launch by default.

**Decentralized sim (online, no central planner):** `scripts/decentral_nav_sim.py` is a pure-Python (numpy/scipy, no ROS/Gazebo) multi-robot navigation sim that complements the centralized CBS above: every robot plans only from its own state plus neighbours' observed positions/velocities, so there is no conflict-free guarantee, only low collision rates, in exchange for no global solve.
- Controllers (`--ctrls`): `pref` (follow the BFS distance-field gradient, no avoidance), `vo` (velocity-obstacle sampling), `mppi` (sampling MPC with neighbour-collision cost), `mppi_prior` (MPPI whose sample mean is biased by a cooperative prior, in the spirit of CoRL-MPPI arXiv 2511.09331, CFU-MPPI 2510.16905 and Step-MPPI 2604.01539).
- Scenarios (`--scenarios`): `swap` (robots on a circle cross to the antipode, open world), `maze` (random starts/goals in a cropped MovingAI map, needs `~/inspiration/movingai_maps/maps/den312d.map`), `convoy` (followers share the leader's goal).
- Metrics per run: `success`, `makespan`, `delay` (vs. ideal travel time), `collisions` (distinct colliding pairs), `coll_ticks`, `n`.
- Run: `python3 src/rosnav_bot/scripts/decentral_nav_sim.py bench --n 8 --seeds 10` (table) or `... gif --scenario swap --ctrl mppi_prior` (GIF to `images/decentral_nav/`). Tests: `test/test_decentral_nav_sim.py`.
- Results (8 robots, 8 seeds, 90 s cap; success % / collision pairs per run; `images/decentral_nav/bench.md`, GIFs with trails alongside):

  | scenario | pref (no avoidance) | vo | mppi | mppi_prior |
  |---|---|---|---|---|
  | swap | 100 / 18.8 | 100 / 0 | 100 / 2.8 | 100 / 0 |
  | maze | 100 / 2.1 | 100 / 0 | 88 / 0.75 | 88 / 0 |
  | convoy | 100 / 3.0 | 100 / 0.25 | 88 / 0 | 88 / 0 |

  Honest read: sampled VO is the best controller here (fastest, no deadlocks); `mppi_prior` removes plain MPPI's collisions but is slower and no more reliable. A learned prior (`decentral_nav_learned_prior.py`, imitation + DAgger) beat its first version but not the heuristic prior (`images/decentral_nav/learned_prior.md`). Versus centralized PP/ECBS on random grids, decentralized failed 12-25% of runs (stalls) while PP/ECBS solved all (`images/decentral_nav/vs_cbs.md`). Sim blocks robot overlap, so collision counts for decentralized runs are lower bounds on risk. Small samples: read as trends.

- True ORCA (2026-11-20): `orca_velocity` in `decentral_nav_sim.py` is real ORCA (van den Berg 2011): one half-plane per neighbour (tau 3 s, share 0.5; parked/pedestrian neighbours share 1.0), one per nearby wall point (tau 1 s, full share), 2-D LP closest to the preferred velocity, 3-D LP fallback when infeasible; the old `vo` is a sampled VO, not ORCA. 8 robots, 8 seeds, 90 s (`images/decentral_nav/bench_orca.md`), success % / makespan s / collision pairs:

  | scenario | vo | mppi_prior | orca |
  |---|---|---|---|
  | swap | 100 / 12.5 / 0 | 100 / 16.5 / 0 | 100 / 12.2 / 0 |
  | maze | 100 / 44.8 / 0 | 88 / 49.8 / 0 | 100 / 44.6 / 0 |
  | convoy | 100 / 50.9 / 0.25 | 88 / 59.3 / 0 | 75 / 42.6 / 0.12 |
  | corridor | 75 / 28.6 / 0.25 | 100 / 38.1 / 0.12 | 100 / 28.9 / 0 |
  | crowd | 100 / 30.3 / 0 | 100 / 34.4 / 0.12 | 100 / 25.9 / 0 |

  Honest read: ORCA ties or beats `vo` on swap, maze, corridor and crowd (no robot collisions, fastest crowd; 0.38 ped contacts/run vs 0 for `vo`, since pedestrians only get a 3 s half-plane, no personal-space cost) but is worse on convoy (75%: followers chase a moving leader slot and jam). Exactly symmetric 4/8-robot circle swaps can deadlock in the centre (no tie-break; 5 cm start jitter fixes it; the sim's seeded swap scenario is unaffected). 8 seeds: trends, not proof.

**Decentralized sim -> Nav2/ROS 2 (`controller:=decentral`, experimental):** `scripts/decentral_nav_node.py` runs the sim's `vo` / `mppi_prior` math inside each robot's namespace. Inputs: its own Nav2 `/robotN/plan` (replaces the BFS gradient: `PlanWorld` subclasses the sim's `World`, `pref_dir` = a point 1 m ahead on the plan, `dist_field` = remaining plan length + distance to the plan), neighbours' poses (TF `<name>/base_link` in the plan frame) and twists (`/<name>/odom`, param `neighbors`), and optionally `/robotN/scan` (points >0.35 m from the plan become blocked 1 m cells). Output: `/robotN/cmd_vel_nav`, via a unicycle tracker (turn to the desired heading, forward speed x cos(error), slew-limited; vx,vy from the holonomic sim -> v,w). Watchdog: no plan / plan older than `plan_timeout` (15 s) / no TF -> zero Twist. The core is ROS-free (`compute_velocity`, `track_unicycle`; `test/test_decentral_nav_node.py`). Launch: `multi_robot.launch.py controller:=decentral decentral_ctrl:=vo|mppi_prior` starts one node per robot and sends each `controller_server`'s velocity to an unused topic (same trick as `controller:=mpc`); Nav2 still does planning, BT and goal handling.
- Verified (2026-11-19, headless Gazebo + Nav2, `vo`, scenarios from `scripts/decentral_gz_scenarios.py`, runner `decentral_gz_run.py`): corridor 1.5 m x 10 m with 2 robots swapping rooms 2/2 reached in 47.5 s, 0 collisions (min pair distance 0.71 m); swap on a 5 m circle with 4 robots 4/4 in 25.4 s, 0 collisions (0.70 m). Unit tests: 7 in `test_decentral_nav_node.py`.
- What had to be fixed to get there (each was a silent 0/2): (1) the sim's 1 m blocked cells made a 1.5 m corridor ~1 m wide, so VO saw no admissible velocity - collision tests now use the exact scan points (`PlanWorld.ok`); (2) AMCL diverged in the featureless box map and put robots inside walls - scenario commands use `prebuilt_localization:=static`; (3) with `controller:=decentral` the neighbour is already handled by the node, but it also inflated to lethal in the GLOBAL costmap over the robot's own cell and NavFn failed to plan - the global costmap's obstacle sources are cleared for decentral robots; (4) Nav2's goal checker also needs `yaw_goal_tolerance`, and the node never rotated to the goal heading, so every goal stopped ~0.16 m short and the controller aborted on progress - the node now rotates in place near the goal.
- Near-goal dither fix (2026-11-20, **offline only: unit tests + replay, live head-on swap still pending**). Evidence: `local/dgz/corridor_2_mppi_prior.launch.log` robots hover at goal_d 0.31-0.38 m with `desired~(0,0)` and `blocked_cells=9-11`; the swap log shows 5-6 blocked cells at ~0.9 m out. Causes found: (a) 1 m blocked cells centred within ~0.5 m of the plan and around the goal made the mppi_prior cost field inf / `clear<1` (+30) on the last metre, VO/MPPI then output ~0; (b) `mppi_prior`'s id-priority yield fired against a neighbour parked at its own goal (both speeds <0.15), sending the higher-id robot sideways/backwards forever; (c) no heading memory, so a noisy argmin flipped the desired heading and the tracker spun. Changes in `decentral_nav_node.py`: coarse cells only if their centre is >0.8 m from the plan and >1.5 m from the goal (exact scan points still do collision checks; the sim's grid is fixed at 1 m, so true 0.2-0.3 m cells would need a sim change); neighbours parked (<0.05 m/s) within 0.5 m of the end of their own `/<n>/plan` are static obstacles (velocity zeroed, no yield); within 1 m of the goal the robot drives the plan straight in at `max(0.2, 0.8*d)` m/s unless a neighbour sits on that stretch (then VO as before); `HeadingHysteresis` (hold heading for <0.12 rad changes, a >=1.2 rad flip must persist 5 ticks, meanwhile half speed) plus a 0.05 rad deadband in `track_unicycle`; every decision change logs `why -> handoff|avoid|follow|creep|hysteresis ...`. Prior art used: Nav2 RPP/regulated approach slow-down near goal (handoff), deadband+persistence smoothing as in ORCA/VO oscillation remedies (hysteresis). Tests: 27 pass (`test_decentral_nav_node.py` + sim), incl. replay of a noisy 400-tick approach through a 1.4 m corridor. Pending: live head-on swap/corridor in Gazebo to confirm robot1 now arrives and robot2's goal no longer aborts.
- ORCA live in Gazebo + Nav2 (2026-11-20, `controller:=decentral decentral_ctrl:=orca`, headless, domain 171, one run each, `scripts/decentral_gz_run.py`): **swap_4 4/4 reached, makespan 34.4 s, 0 collision pairs, min pair 0.61 m** (vo, 2026-11-19: 25.4 s, 0.70 m; mppi_prior numbers not re-checked here). **corridor_4 0/4** (head-on deadlock in the 1.5 m corridor: all robots stop at 8-12 m from goal, 0 collisions, min pair 0.64 m; offline sim corridor is 100% so this is a live/Nav2-wrapper gap, not fixed). Plain ORCA first deadlocked the symmetric swap at the centre (0/4 twice, all velocities ~0, a stopped neighbour is a static wall). Node-side fixes in `decentral_nav_node._orca_command`: preferred velocity rotated 10 deg CCW while a moving neighbour is within 3 m (all pass on the same side) plus the `mppi_prior`-style id-priority sidestep for two mutually stopped robots; 3rd run then succeeded (single run: noisy, not proof). `orca` added to `CTRLS`, launch arg docs, 8 new unit tests. Video: recorded locally, not committed (sim top-down camera sensor bridged to ROS, sim-time stamped; sim image only, no desktop/RViz). Runner scripts in `local/dgz/orca/`.
- ORCA corridor deadlock, offline root cause + fix (2026-11-20, **live corridor_4 still unverified**): reproduced in a 4-instance head-on harness (`test_decentral_nav_node.py::_run_corridor_swap`, 1.5 m walls as scan returns, 10 Hz, hysteresis + unicycle tracker): two robots park nose to nose at the centre. Cause: `sim.orca_velocity` takes wall points from the PlanWorld's 1 m cost-field cells, so 0.75 m walls became walls at +-0.5 m and the +-0.15 m lane left no sidestep (ORCA output ~0). Fix: `_ExactWalls` feeds ORCA the exact scan returns (voxel-thinned, within 1.4 m, neighbour bodies removed so they stay reciprocal neighbours). Second bug: the id-priority stall breaker compared row indices, but the node is always row 0, so it never fired live; `compute_velocity(..., ids=)` now passes global robot ranks and the breaker logs `why -> stall-break`. Harness result: 4/4 in ~41 s, min pair 0.65 m (before: 0/4). vo/mppi_prior untouched. Not yet re-run in Gazebo; the scan-side behaviour (neighbour bodies, noise, Nav2 replans) may still differ from the harness.
- Stall tools (2026-12-02): `scripts/stall_hunter.py` fuzzes `compute_velocity` (no ROS) for near-zero output short of the goal: 300 cases each, `mppi_prior` 1 shallow slowdown, `vo` 0, so the live corridor stall (robot2 ~0.3 m from goal, 10 blocked cells) is not in the stateless function. `scripts/tick_replay.py` + node param `record_path:=<file.jsonl>` (default off) log every live tick's inputs/outputs; `tick_replay.py replay|stalls <file>` re-runs them offline and lists stall stretches, so one live stall can be reproduced without Gazebo. Tests: `test_tick_replay.py`.
- Social nav time limit and side-commit (2026-12-02, offline `social_nav_core.py`, risk planner, 24 pedestrians, `max_t` 60 s, 12 samples, sigma_scale 0.5): on 30 fresh seeds (100-129) goal rate 83%, collision rate 23%; the earlier 6/8 goals, 4/8 collisions came from an 8-seed draw. A side-commit penalty (`w_side` 4.0, penalises switching the passing side) tuned on seeds 10-17 passed 8 seeds but on the 30 seeds was worse: goals 77%, collisions 37%, so it was removed. Declared rule: better only if collisions >= 15 points lower and goals not > 15 points lower. Limits: the crowd walks straight and does not react to the robot; a 20 s `compare` run does not show the 60 s behaviour.
- NOT verified: `mppi_prior` live, 8 robots live (the stack did not finish booting at load ~40), crowd with walking people live, any run longer than ~2 min. `vo` can still stall head-on if both robots start exactly mirrored; `mppi_prior` has a yield rule for that.

### Behavior Trees in Multi-Robot Mode

Each robot runs its own namespaced Nav2 BT navigator:
- `/robot1/bt_navigator`
- `/robot2/bt_navigator`

The custom tree in `config/bt/navigate_w_recovery.xml` is still a single-robot recovery tree:
- compute path
- follow path
- on failure: backup, spin, clear costmaps, wait

The fleet-management layer sits outside the BT. It coordinates missions and recovery around Nav2; it does not replace Nav2 with a centralized multi-robot behavior tree.

---

## 11b. Open-RMF Traffic Scheduling (experimental)

Section 11's `priority_collision_avoidance.py` / `deadlock_recovery.py` are reactive — robots yield to each other only once a conflict is imminent, with no global schedule. `rmf_fleet.launch.py` adds real Open-RMF traffic scheduling on top of the same Nav2 stacks instead: `rmf_traffic_schedule` negotiates conflict-free itineraries across the whole fleet *before* robots move, and `rmf_task_dispatcher` assigns submitted tasks (patrol loops, for now) to whichever registered robot can do them.

Open-RMF ships as system packages (`ros-humble-rmf-*`, apt-installed) — it is not a dependency of the rest of this repo, only of this optional integration.

Pieces:

| Piece | Package | Role |
|---|---|---|
| `rmf_traffic_schedule` | `rmf_traffic_ros2` | Traffic scheduler — negotiates conflict-free paths across the fleet |
| `rmf_task_dispatcher` | `rmf_task_ros2` | Assigns submitted tasks to registered robots |
| `rmf_fleet_adapter.py` | this package | Thin entry point → `rosnav_bot.rmf.adapter.main()`. Registers `robot1..robotN` as one RMF fleet; bridges RMF path commands to each robot's existing `/{ns}/navigate_to_pose` |
| `rmf_submit_task.py` | this package | CLI to submit a patrol task over `/task_api_requests` |

The adapter logic lives in the `rosnav_bot/rmf/` Python package, not in the script itself:

| Module | Role |
|---|---|
| `config.py` | Loads `config/rmf_fleet.yaml` (+ the `locations.yaml` it references) into an `RmfFleetConfig` dataclass |
| `graph_builder.py` | Builds the RMF nav graph from `locations` + `lanes` in the config — no hardcoded waypoint table |
| `robot_command.py` | `Nav2RobotCommand` — the `RobotCommandHandle` implementation bridging RMF to Nav2 |
| `docking.py` | Pluggable `DockingPlugin` interface (`aruco`, `noop`, or `module.path:ClassName`) |
| `adapter.py` | Assembles the above and runs the adapter (`run_adapter()` / `main()`) |

Architecture:
- Everything customizable lives in `config/rmf_fleet.yaml` (+ `config/locations.yaml`) — no Python edits needed for a new map's rooms/corridors, lane topology, vehicle limits, battery placeholders, or task-acceptance policy.
- The nav graph is built at startup from `config/locations.yaml` (one RMF waypoint per named location) connected per the `lanes:` list in `rmf_fleet.yaml` (star topology through `hallway` by default).
- `Nav2RobotCommand` (one per robot namespace) turns RMF's `follow_new_path` waypoint sequence into ordinary `NavigateToPose` action calls against that robot's Nav2 stack, and reports live position back to RMF from `/{ns}/amcl_pose`.
- Because the graph is anchored to fixed map-frame coordinates, this only works with `multi_robot.launch.py explore:=false` (static map + AMCL) — SLAM/explore mode has no fixed map for the graph to sit on.
- Battery/task-planner parameters come from `rmf_fleet.yaml`'s `battery:` section — there is no real battery telemetry in this sim yet, so `account_for_drain` is off by default.
- `dock()` hands off to the configured `docking.plugin` (`aruco` by default → `aruco_dock.py`, or `noop` for bring-up; can be overridden with `--docking` or a custom `module.path:ClassName`). Per-dock marker/staging/charge settings live in `config/docks.yaml`. Visual docking retries with soft reverse and Nav2 restage; `stop()` / interrupt cancel the dock subprocess.
- `rmf_fleet.launch.py` accepts `rmf_config:=/path/to/my_rmf_fleet.yaml` and `docking:=noop|aruco|module:Class` to override the config file's own settings without editing it.
- For `drive_type:=diff` (the default), `multi_robot.launch.py` also brings up Nav2's own `opennav_docking` `docking_server` per robot (its own small `lifecycle_manager_docking`), configured via the `docking_server:` section in `nav2_multirobot_params.yaml`. Its `SimpleChargingDock` plugin consumes the same `/{ns}/detected_dock_pose` that `aruco_dock.py` publishes — the two docking paths (RMF's `ArucoDockingPlugin` subprocess flow and Nav2's native `docking_server` action) share one visual-detection source but are otherwise independent. mecanum/ackermann have no tuned `docking_server:` section, so it's skipped for those drive types.

Run:

```bash
# 1. Static-map fleet (RMF's graph needs fixed map-frame coordinates)
ros2 launch rosnav_bot multi_robot.launch.py explore:=false robot_count:=2

# 2. RMF traffic scheduling + task dispatch + fleet adapter
ros2 launch rosnav_bot rmf_fleet.launch.py robot_count:=2

# 3. Submit a patrol task and watch the fleet negotiate shared corridor space
ros2 run rosnav_bot rmf_submit_task.py patrol room_a room_b --rounds 2
```

`rmf_submit_task.py`'s payload shape (envelope + `task_request` fields) is verified against the upstream `open-rmf/rmf_api_msgs` JSON schemas and `open-rmf/rmf_demos`'s `dispatch_patrol.py` reference implementation — not yet exercised against a live `rmf_task_dispatcher` in this repo, but the shape itself is confirmed correct. If a live dispatcher still rejects it, `ros2 topic echo /task_api_responses` while resubmitting will show why.

---

## 12. 2D vs 3D LiDAR

| | 2D LiDAR (`lidar.xacro`) | 3D LiDAR (`lidar3d.xacro`) |
|---|---|---|
| Channels | 1 horizontal ring | 16 vertical channels |
| Bridge topic | `/scan_raw` (LaserScan) | `/points` (PointCloud2) |
| Nav2 / SLAM input | Native after filter chain → `/scan` | `pointcloud_to_scan` → `/scan_raw`, then same filter chain |
| Typical use | Navigation, SLAM | 3D mapping + projected `/scan` for Nav2 |

In this repo you do **not** hand-edit the URDF for 3D — pass `lidar_type:=3d` to
`slam_nav.launch.py` / `multi_robot.launch.py` (diff-drive only). That swaps in
`lidar3d.xacro`, the matching `gz_bridge_3d*.yaml`, and
`scripts/pointcloud_to_scan.py` (or `pointcloud_to_laserscan` if installed).

```bash
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=3d octomap:=true
ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi lidar_type:=3d slam_algo:=3d
# Optional mount / FOV: lidar3d_height:=0.25 lidar3d_vfov_deg:=10
```

### Scan cleaning chain (before SLAM / Nav2)

Everything that consumes lidar for mapping or costmaps sees **`/scan`**, never the
raw Gazebo feed. Pipeline in `slam_nav.launch.py`:

```
/points (3D only) ──► pointcloud_to_scan ──► /scan_raw
                                              │
/scan_raw (2D bridge) ────────────────────────┤
                                              ▼
                                    laser_filters
                                    (range + shadows)
                                              │
                         scan_gate:=true (default)
                                              ▼
                                    /scan_pre ──► scan_quality_gate ──► /scan
                         scan_gate:=false
                                              ▼
                                            /scan
```

| Stage | Config / script | What it drops |
|---|---|---|
| `laser_filters` | `config/laser_filters.yaml` | Near-range band, beyond max range, shadow/veiling points at corners |
| `scan_quality_gate` | `scripts/scan_quality_gate.py` | **Malformed** frames: empty `frame_id`, zero/backwards stamp, broken angle/range metadata, beam-count vs angles mismatch, sudden beam-count jump, too many NaNs, too few finite in-range hits |

`laser_filters` cleans *content*; the gate rejects *structurally* bad messages so
`slam_toolbox` / Cartographer / RTAB-Map never integrate them. Disable with
`scan_gate:=false`. Monitor-only (no remapping):

```bash
ros2 run rosnav_bot scan_quality_gate.py --ros-args -p use_sim_time:=true
# logs: scans ok=… rejected=… (reasons: …)
```

---
**Optional cloud filter (`cloud_filter:=true`, 3D lidar, default off).** Runs `scripts/pointcloud_filter.py` (numpy): crop box, sensor-frame ground removal (`ground_z` = -(lidar3d_height - 0.08)), 10 cm voxel grid, `/points` -> `/points_filtered`. Only RTAB-Map's `scan_cloud` (`slam_algo:=3d`) reads the filtered cloud; costmaps and the 2D scan projection keep `/points`. Launch-checked only (arg parses, py_compile); not yet compared against the unfiltered map quality/CPU.


## 13. Adding a Camera Sensor (RGB / Depth)

Cameras are added as a URDF xacro file, similar to `lidar.xacro`.

### RGB camera (`camera.xacro`) — example snippet
```xml
<gazebo reference="camera_link">
  <sensor name="camera" type="camera">
    <always_on>true</always_on>
    <update_rate>30</update_rate>
    <topic>image_raw</topic>
    <gz_frame_id>camera_link</gz_frame_id>
    <camera>
      <horizontal_fov>1.047</horizontal_fov>
      <image>
        <width>640</width>
        <height>480</height>
        <format>R8G8B8</format>
      </image>
      <clip><near>0.1</near><far>100</far></clip>
    </camera>
  </sensor>
</gazebo>
```

Include it in `robot.urdf.xacro`:
```xml
<xacro:include filename="camera.xacro" />
```

Bridge to ROS 2 (add to `gz_bridge.yaml`):
```yaml
- ros_topic_name: "/image_raw"
  gz_topic_name: "/image_raw"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS
- ros_topic_name: "/camera_info"
  gz_topic_name: "/camera_info"
  ros_type_name: "sensor_msgs/msg/CameraInfo"
  gz_type_name: "gz.msgs.CameraInfo"
  direction: GZ_TO_ROS
```

### Depth camera (RGBD) / VSLAM

`rgbd_camera.xacro` mounts an RGB-D sensor on the same `camera_link` as the RGB camera
(mutually exclusive with RGB-only `camera.xacro`).

**Enable:**
- `enable_rgbd:=true` — depth for Nav2 costmaps / perception (independent of SLAM algo)
- `slam_algo:=vslam` — forces RGB-D + RTAB-Map visual SLAM (`Reg/Strategy=0`, `Grid/Sensor=1`)

Bridge configs (`gz_bridge_rgbd.yaml` / `gz_bridge_3d_rgbd.yaml`) publish:
- `/camera/image_raw` — RGB
- `/camera/depth/image_raw` — depth image (`32FC1`)
- `/camera/camera_info`
- `/camera/depth/points` — depth PointCloud2 → VoxelLayer source `depth`

RTAB-Map camera QoS is set to **Reliable** so it matches `ros_gz_bridge` publishers
(BEST_EFFORT would never match).

```bash
# Depth-aware Nav2 (keep 2D slam_toolbox) — costmaps use /camera/depth/points
ros2 launch rosnav_bot slam_nav.launch.py enable_rgbd:=true

# 3D lidar + depth camera together
ros2 launch rosnav_bot slam_nav.launch.py lidar_type:=3d slam_algo:=3d enable_rgbd:=true octomap:=true

# Visual SLAM (RGB-D registration)
ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=vslam world_name:=cafe
# Localization + Nav2 (no AMCL):
ros2 launch rosnav_bot slam_nav.launch.py slam:=false slam_algo:=vslam rtabmap_db:=/path/to.db
```

Prefer textured Fuel worlds (`cafe`, `lake_house`, …) for VSLAM — see README §10b.
`slam_algo:=3d` is separate: lidar ICP + RGB bag-of-words only (RGB-only camera unless `enable_rgbd:=true`).

Full SLAM backend matrix (including **Cartographer**, **multisensor**, **cslam**, and
the headless **benchmark**) → **§3**.

Both `camera.xacro` and `rgbd_camera.xacro` render at **640×480** by default, RGB 15 Hz /
RGB-D 10 Hz (was 1280×960 at 30/15 Hz; dropped because the load starved the controller and
triggered the TF freeze, §TF freeze). 4:3 and the 90° horizontal FOV are unchanged, so framing
holds. Override with `ROSNAV_CAM_W` / `ROSNAV_CAM_H`. `gs_capture.py`'s `image_width`/`image_height`
params default to the same values so its intrinsics stay correct (change both together).

### Overview camera (`world_monitor_cam`)

Every world file has a fixed, static third-party camera named
`world_monitor_cam`, bridged to `/world_monitor/image_raw`
(`gz_bridge.yaml`/`gz_bridge_rgbd.yaml`) and shown in `bot.rviz`'s "World
Monitor" Image display — useful for watching the robot from outside its own
sensors without opening the Gazebo GUI (works headless). `hospital.world`'s
is hand-tuned to frame the ArUco dock marker; the rest use a generic
spawn-relative placement (elevated, looking back down at the robot's start
point) that hasn't been individually verified per world — retune the
`<pose>`/`<clip><far>` in the world file if it clips geometry or misses the
interesting area.

### Mobile robot / arched camera mount
Mount the camera link at any offset from `chassis`:
```xml
<joint name="camera_joint" type="fixed">
  <parent link="chassis"/>
  <child link="camera_link"/>
  <origin xyz="0.15 0 0.20" rpy="0 0 0"/>  <!-- front, raised -->
</joint>
```

### YOLO object detection (`yolo_detector.py`) — pluggable, off by default
Optional add-on node — nothing else in the stack depends on it, and it's disabled
unless explicitly turned on.

```bash
pip install ultralytics   # not a rosdep, install once
ros2 launch rosnav_bot slam_nav.launch.py enable_yolo:=true
# tune it:
ros2 launch rosnav_bot slam_nav.launch.py enable_yolo:=true \
  yolo_model:=yolov8n.pt yolo_confidence:=0.6 yolo_classes:=person,chair
```
Subscribes to `camera/image_raw`, runs Ultralytics YOLO inference at a fixed,
throttled rate (`max_rate_hz` param, decoupled from the camera's publish rate
so slow inference never backs up the image queue), and publishes:
- `yolo/detections` (`vision_msgs/Detection2DArray`)
- `yolo/image_annotated` (`sensor_msgs/Image`, boxes + labels drawn in)

If `ultralytics` isn't installed, the node logs the install command and exits
rather than spinning uselessly. Runs standalone too:
`ros2 run rosnav_bot yolo_detector.py --ros-args -p namespace:=robot1`.

**Testing it:** `worlds/warehouse.world` includes a few Gazebo Fuel objects that
map to real COCO classes — 2 people, a chair, a fire hydrant, a suitcase (the
rest of the world is hand-built primitives; see the world file header). gz sim
downloads and caches them on first launch (`~/.gz/fuel`, one-time, needs
internet); after that it's instant like everything else. They're spread near
the staging-zone edges and loading dock, out of the camera's 8 m range from
the *default* generic spawn — drive/explore toward them, or override
`spawn_x`/`spawn_y`/`spawn_yaw` to start closer, to get a detection quickly.

**Fine-tuning for sim assets:** stock `yolov8n.pt` (COCO) often misses low-poly
Gazebo furniture (see §29). Collect frames with `yolo_collect.py`, annotate
YOLO-format `labels/*.txt`, then `yolo_train.py` — deploy the resulting
`best.pt` via `yolo_model:=…`. Full pipeline → §35.

---

## 14. New Tool Scripts

### `fleet_manager.py` — Product-like fleet CLI
```bash
ros2 run rosnav_bot fleet_manager.py list          # list active robots
ros2 run rosnav_bot fleet_manager.py status        # map/SLAM/Nav2 (/map, /map_merged, /map_fused)
ros2 run rosnav_bot fleet_manager.py add robot3 1.0 2.0   # dynamic spawn
ros2 run rosnav_bot fleet_manager.py teleop robot1 # keyboard control
ros2 run rosnav_bot fleet_manager.py goto robot2 3.0 -1.0 # nav goal
ros2 run rosnav_bot fleet_manager.py dock robot1           # navigate to charging_dock
ros2 run rosnav_bot fleet_manager.py undock robot1         # back away 0.5 m from the dock
ros2 run rosnav_bot fleet_manager.py explore robot2        # frontier
ros2 run rosnav_bot fleet_manager.py savemap /tmp/my_map   # auto-picks /map_merged|/map_fused|/map
ros2 run rosnav_bot fleet_manager.py stop robot1           # cancel nav
```

`status` and `savemap` watch `/map`, `/map_merged`, and `/map_fused`, so multi-SLAM
and scan-fusion fleets report/save the right OccupancyGrid without remapping by hand.

### `multi_teleop.py` — Interactive multi-robot keyboard teleop
```bash
ros2 run rosnav_bot multi_teleop.py
# → shows robot list, select one, drive it, switch with R, spawn new with N
```

### `scan_quality_gate.py` — Reject malformed LaserScans before SLAM

See §12. Default mode is **monitor** (log rejects); `slam_nav` launches it in
**gate** mode between `laser_filters` (`/scan_pre`) and `/scan`.

```bash
# Monitor a live stack
ros2 run rosnav_bot scan_quality_gate.py --ros-args -p use_sim_time:=true

# Manual gate (if you remapped laser_filters → scan_pre yourself)
ros2 run rosnav_bot scan_quality_gate.py --ros-args \
    -p mode:=gate -p use_sim_time:=true \
    -r scan_in:=scan_pre -r scan_out:=scan
```

---

## 15. Custom Obstacle Avoidance (`navigation.py`)

A simpler alternative to Nav2 — a 4-state finite state machine:

```
GOAL_SEEK ──obstacle──► FIND_CLEAR ──aligned──► MOVE_CLEAR ──moved──► REALIGN
    ▲                                                                      │
    └──────────────────────────────────────────────────────────────────────┘
```

Uses only `/scan` (LiDAR) and `/odom`, no map required. Good for unstructured environments but does not do global path planning.

---

## 16. Repository Organization (Recommended)

For this repo, a cleaner layout helps debugging and repeatability:

- Keep ROS package source under `src/rosnav_bot/` only.
- Generated maps live in `src/rosnav_bot/maps/` (`map_*.yaml` / `map_*.pgm`).
- Docs at repo root: `README.md` (quickstart), `concepts.md` (deep reference).
- Launch everything with `ros2 launch` / `ros2 run` — see README §2–§5.


## 17. A* Path Planner (`path_planning.py`)

Standalone global planner using the **A\* algorithm**:
- Converts the world to a discrete grid.
- Uses Euclidean distance as the heuristic.
- Supports 8-direction movement (including diagonals).
- Subscribes to `/map` (`OccupancyGrid`) and treats occupied/unknown cells as obstacles (with `safety_margin` inflation).
- If no map arrives within `map_wait_sec`, falls back to a tiny hardcoded demo obstacle set for offline smoke tests.

> Note: this is a teaching/demo planner — Nav2's `planner_server` is what the stack uses in real runs. Coverage (`coverage_planner.py`) already plans from `/map` independently of this script.

```bash
# With a live map (SLAM or map_server):
ros2 run rosnav_bot path_planning.py

# Custom start/goal (metres, map frame):
ros2 run rosnav_bot path_planning.py --ros-args \
  -p start_x:=0.0 -p start_y:=0.0 -p goal_x:=3.0 -p goal_y:=-1.0
```

---

## 17b. Navigation Platforms (AMR matrix)

Two independent launch args pick **how it moves** vs **how it looks**:

| Arg | Changes | Values |
|---|---|---|
| `drive_type` | Physics + Gazebo plugin + Nav2 params | `diff` (default) · `mecanum` · `ackermann` |
| `robot_model` | Chassis **visual** only (same footprint / wheels / Nav2) | `custom` (default) · `mir100` · `husky` |

`mir100` / `husky` only work with `drive_type:=diff`. Mixing them with mecanum/ackermann is ignored (warning in the log). **Husky is not car-like** — it is a skid-steer *look* on diff drive; car-like motion is `drive_type:=ackermann` only.

### All vehicles at a glance

| Vehicle | Launch knobs | Motion | Turn in place? | Strafe? | Nav2 | Sensors (always / optional) |
|---|---|---|---|---|---|---|
| Diff box | `drive_type:=diff` | Forward + rotate | Yes | No | DWB (Humble) or `controller:=mppi` | **2D lidar + IMU**; `lidar_type:=3d` OK; camera via `enable_camera` / `enable_rgbd` |
| MiR100 look | `robot_model:=mir100` | Same as diff | Yes | No | Same as diff | Same as diff (mesh skin only) |
| Husky look | `robot_model:=husky` | Same as diff | Yes | No | Same as diff | Same as diff (mesh skin only) |
| Mecanum | `drive_type:=mecanum` | Holonomic | Yes | Yes (`vy`) | `max_vel_y` unlocked | **2D lidar + IMU** (no 3D lidar path); camera opt-in |
| Ackermann (car-like) | `drive_type:=ackermann` | Front steer, ~0.66 m min radius | No | No | Always MPPI + Reeds-Shepp | **2D lidar + IMU** (no 3D lidar path); camera opt-in |

Shared footprint ≈ 0.55 × 0.4 m so costmaps stay consistent across skins. Lidar is on for every platform (`lidar.xacro` → `/scan` after the §12 filter chain). Camera defaults **off** in `slam_nav` (render cost); forced on for YOLO / `slam_algo:=vslam` / `enable_rgbd:=true` / `slam_algo:=3d` (RGB for RTAB loop-closure).

```bash
# Diff / skins / holonomic / car-like (SLAM or slam:=false both work)
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=diff
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital robot_model:=husky
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital robot_model:=mir100
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=mecanum
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=ackermann safety:=true

# Headless smoke: /clock /odom /scan /map + short drive for all five
./src/rosnav_bot/scripts/smoke_amr_matrix.sh
# WORLD=maze BOOT_WAIT_S=50 ./src/rosnav_bot/scripts/smoke_amr_matrix.sh
```

Deep dives: §18 mecanum · §18b ackermann · §19 MiR100 · §20 Husky · §12 lidar.

---

## 18. Mecanum (Holonomic) Drive

`robot.launch.py drive_type:=mecanum` swaps the standard 2-wheel differential
base for a 4-wheel holonomic base that can strafe sideways and move diagonally
without rotating first.

### What changes vs diff drive
| Piece | Diff drive | Mecanum |
|---|---|---|
| URDF | `robot.urdf.xacro` → `robot_core.xacro` (2 driven rear wheels, 2 fixed low-friction front casters) | `robot_mecanum.urdf.xacro` → `robot_core_mecanum.xacro` (all 4 wheels driven, `continuous` joints) |
| Gazebo plugin | `gazebo_control.xacro`, `gz::sim::systems::DiffDrive` | `gazebo_control_mecanum.xacro`, `gz::sim::systems::MecanumDrive` (native to gz-sim7/8, no custom plugin needed) |
| Nav2 controller (Humble/DWB) | `nav2_params.yaml` — `max_vel_y: 0.0`, `vy_samples: 1` (no lateral motion), includes `RotateToGoal` critic | `nav2_params_mecanum.yaml` — `max_vel_y`/`min_vel_y` unlocked to ±0.5, `vy_samples: 10`, `RotateToGoal` dropped (holonomic robots don't need to pre-rotate) |
| Nav2 controller (Jazzy/MPPI) | `nav2_params_jazzy.yaml` — `motion_model: "DiffDrive"` | `nav2_params_mecanum_jazzy.yaml` — `motion_model: "Omni"` |

The `MecanumDrive` plugin takes `vx`/`vy`/`wz` from `cmd_vel` (via the same
`cmd_vel_safe` bridge topic diff drive uses) and computes wheel spin
kinematically. It doesn't simulate actual roller geometry, so wheel friction
in `robot_core_mecanum.xacro` is tuned low-but-uniform (`mu1`/`mu2` = 0.3) as
a compromise — enough grip to drive forward, permissive enough to strafe.
True anisotropic roller friction (`fdir1`, full grip along the roller,
frictionless across it) is a native-SDF technique used in Gazebo's own
`mecanum_drive.sdf` demo world, but isn't reliably expressible through the
`<gazebo reference="...">` URDF extension tags this repo's xacro pipeline
uses.

### Try it
```bash
ros2 launch rosnav_bot robot.launch.py drive_type:=mecanum headless:=true rviz:=false

# strafe sideways with no rotation:
ros2 topic pub -r 20 /cmd_vel_safe geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.3, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

---

## 18b. Ackermann (Car-Like) Drive

`robot.launch.py drive_type:=ackermann` swaps in a 4-wheel car-like base:
two fixed rear drive wheels plus two front wheels that steer through a small
knuckle link (`front_left_steering_link` / `front_right_steering_link`),
each yawing about Z relative to the chassis before spinning about its own axle.

| Piece | Diff drive | Ackermann |
|---|---|---|
| URDF | `robot.urdf.xacro` → `robot_core.xacro` | `robot_ackermann.urdf.xacro` → `robot_core_ackermann.xacro` (rear wheels: `continuous` joints on `base_link`; front wheels: `revolute` steering joint → steering link → `continuous` wheel joint) |
| Gazebo plugin | `gazebo_control.xacro`, `gz::sim::systems::DiffDrive` | `gazebo_control_ackermann.xacro`, `gz::sim::systems::AckermannSteering` (native gz-sim system — same one used in gz-sim's own `ackermann_steering.sdf` demo world) |
| Nav2 controller | DWB (Humble default) | Always MPPI — `nav2_params_ackermann.yaml`, `motion_model: "Ackermann"`, `AckermannConstraints.min_turning_r: 0.66` (computed from `wheel_base / tan(steering_limit)` = 0.45 / tan(0.6rad)). DWB has no car-like turning-radius constraint, so there's no DWB variant for this drive type. |

The `AckermannSteering` plugin takes the same `cmd_vel` (linear.x, angular.z)
input as `DiffDrive`/`MecanumDrive` and internally solves the steering angle
and per-wheel speeds — Nav2 doesn't need to know about steering joints at all,
it just needs `min_turning_r` so MPPI never plans a path tighter than the
vehicle can actually steer.

### Try it
```bash
ros2 launch rosnav_bot robot.launch.py drive_type:=ackermann headless:=true rviz:=false

# Mapping by manually driving the car-like base:
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital drive_type:=ackermann

# drive forward while turning — steering angle emerges from angular.z:
ros2 topic pub -r 20 /cmd_vel_safe geometry_msgs/msg/Twist \
  "{linear: {x: 0.4, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.3}}"
```

---

### Mecanum DWB needs `RotateToGoal` (2026-11-13)

`nav2_params_mecanum.yaml` once had a velocity smoother that zeroed the sideways (`vy`) limit, so the base never moved (fixed in `67143d8`). With that fixed it still reached about one goal per run: its DWB critic list lacked `RotateToGoal`, so DWB reached each goal's xy and then oscillated on heading (167 `wz` sign flips in 150 s, endless "Failed to make progress"). Adding `RotateToGoal` (scale 32, slowing_factor 5, lookahead_time -1, same as the diff config) took mecanum from 0/3/2 to 7/4/1 goals per 200 s cafe run (diff reaches about 5). Slower speed caps did not help.

**Docker dev loop:** `docker-compose.yml` bind-mounts `src/`, so host edits are picked up without an image rebuild (just re-`colcon build` inside the container). The ORB-SLAM3 sidecar is separate: see `docker/orb_slam3/README.md`.

### Ackermann status (2026-11-10)

A car cannot reach a goal inside its minimum turning circle (0.66 m): the first cafe goal was 1.4 m straight sideways, MPPI output jittered around zero and the car never left the start. `frontier_explorer.py` now takes `min_turning_radius` (set to 0.66 by `slam_nav.launch.py` for `drive_type:=ackermann`, 0 = off elsewhere) and treats goals inside that circle, on their own side of the robot, as "too near" (same cold-start relaxation as `min_goal_dist`). The progress checker is relaxed to 0.3 m / 20 s (a car arcs). **Result 2026-11-11 (cafe, 240 s, load max 14):** first ackermann goals ever, 2 reached / 4 failed, 78.7% explored, 2 missed control cycles (before the filter: 0 goals in every run). Still weak vs diff/mecanum; failures remain ('Failed to make progress'). See `todo.md` A.

## 19. MiR100 Chassis Skin (`robot_model:=mir100`)

Swaps the chassis **visual only** — wheels, sensors (lidar/camera), physics,
and nav2 footprint/tuning are untouched. Only valid with `drive_type:=diff`
(the default).

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital robot_model:=mir100
ros2 launch rosnav_bot multi_robot.launch.py robot_model:=mir100   # fleet-wide
```

### How it's built
- `urdf/robot_core_mir100.xacro` — same as `robot_core.xacro` (identical wheel
  joints, inertials, Gazebo friction) except the chassis `<visual>` is a
  `<mesh>` (`meshes/mir100/visual/mir_100_base.stl`) instead of a `<box>`.
  `<collision>` stays the original box, so costmap/physics behavior is
  unchanged.
- `urdf/robot_mir100.urdf.xacro` — top-level file, mirrors `robot.urdf.xacro`
  but includes `robot_core_mir100.xacro`.
- `_common.urdf_filename_for(drive_type, robot_model)` picks it when
  `robot_model=mir100` (falls back to the normal diff/mecanum/ackermann
  selection otherwise, with a warning if `robot_model=mir100` is combined
  with a non-diff `drive_type`).

### Mesh vendoring
`meshes/mir100/visual/*.stl` are downloaded as static assets from
[DFKI-NI/mir_robot](https://github.com/DFKI-NI/mir_robot) (`humble` branch) —
**not** a git submodule or remote; this repo stays self-contained. BSD-3-Clause,
see `meshes/mir100/README.md` for attribution.

### Scale/placement math
The real MiR100 mesh is ~0.9 × 0.58 × 0.3 m (native STL units). Scaled by
`0.61` and placed at chassis-local origin `(0.275, 0, -0.047)`, it lands at
x:[0.001, 0.549] y:[-0.178, 0.179] z:[-0.035, 0.169] — matching this robot's
existing 0.55 × 0.4 × 0.15 footprint almost exactly (verified by loading the
STL and computing its bounding box directly), clearing the ground (wheel
radius puts ground at z=-0.075) and not overlapping the wheels (which sit at
y=±0.205 to ±0.245, outside the mesh's y-span).

---

## 20. Husky Chassis Skin (`robot_model:=husky`)

Same idea as the MiR100 skin above — chassis **visual only**, same wheels/
physics/nav2 footprint. Only valid with `drive_type:=diff`. This is **not**
ackermann/car-like motion; for that use `drive_type:=ackermann` (§18b).

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital robot_model:=husky
ros2 launch rosnav_bot multi_robot.launch.py robot_model:=husky   # fleet-wide
```

### How it's built
- `urdf/robot_core_husky.xacro` — same wheel joints/inertials/friction as
  `robot_core.xacro`; the `chassis` link's `<visual>` is the Husky hull mesh
  instead of a box (`<collision>` stays the original box). Four extra
  visual-only sibling links (`husky_top_chassis`, `husky_top_plate`,
  `husky_front_bumper`, `husky_rear_bumper`) are fixed-jointed to `chassis`
  to reassemble the rest of the Husky body panels, with joint origins scaled
  by the same factor as the mesh so the pieces still line up correctly.
- `urdf/robot_husky.urdf.xacro` — top-level file, mirrors `robot_mir100.urdf.xacro`.
- `_common.urdf_filename_for()` picks it for `robot_model=husky`, same
  diff-drive-only restriction and fallback warning as mir100.

### Mesh vendoring
`meshes/husky/visual/*.glb` are a flattened, sensor-free export of
Clearpath's `husky_description` chassis meshes. BSD-3-Clause, see
`meshes/husky/README.md`. **They were re-exported through `gltf-transform copy`
before vendoring** — the originals used `EXT_meshopt_compression` (from
`gltfpack`, a web-viewer-oriented compression scheme), which neither
RViz's Assimp nor Gazebo Sim's mesh loader can decode; both failed silently
(spawned the robot with the visual just missing) until decompressed to plain
glTF.

### Scale/placement math
Husky's own hull mesh has its local origin at floor level (matching its
`base_link` collision box's z=0 bottom edge), so it's placed at
chassis-local origin `(0.275, 0, 0)` — same x-offset convention as MiR100 —
scaled by `0.55` to fit the existing 0.55 × 0.4 × 0.15 footprint. The
accessory panel joints reuse husky_description's own relative offsets,
scaled by the same 0.55 factor and shifted by the same (0.275, 0, 0).

### Bug found and fixed along the way: `GZ_SIM_RESOURCE_PATH` missing `share/`
`with_gz_model_path()` in `_common.py` only added `share/rosnav_bot/models`
to `GZ_SIM_RESOURCE_PATH`. sdformat rewrites a URDF's
`package://rosnav_bot/meshes/...` mesh URIs to `model://rosnav_bot/meshes/...`
during URDF→SDF conversion, and gz sim could only resolve that against a
resource path *one level above* `share/rosnav_bot` (i.e. `share/` itself).
That directory was never added, so gz sim silently dropped **every**
`package://`-referenced mesh — confirmed this was already happening for the
MiR100 chassis (it spawned in Gazebo with no visual at all; RViz was fine
since it resolves `package://` directly via `resource_retriever`, a
different code path). Fixed by adding `share/` to the resource path
alongside `models/`; verified both mir100 and husky render correctly in
Gazebo after the fix.

---

## Quick Reference — Launch Files

| Launch file | What it does | Key args |
|---|---|---|
| `robot.launch.py` | Gazebo + robot + Nav2 full bringup with saved map | `map`, `world`, `robot_name`, `spawn_x/y/z/yaw`, `rviz`, `use_sim_time`, `drive_type` (`diff`\|`mecanum`\|`ackermann`) |
| `slam_nav.launch.py` | Gazebo + robot + SLAM/AMCL + Nav2 (+ optional frontier) | `world_name`, `slam` (`true`\|`false` — see §3), `explore`, `slam_algo` (`2d`\|`cartographer`\|`3d`\|`vslam`\|`multisensor`\|`cslam`), `lidar_type`, `rtabmap_db`, `octomap`, `drive_type`, `robot_model`, `controller`, `enable_camera`/`enable_rgbd`, `scan_gate`, `rviz` |
| `slam.launch.py` | Gazebo + robot + SLAM Toolbox mapping mode | `use_sim_time` |
| `multi_robot.launch.py` | Scalable N-robot fleet: SLAM+frontier or shared map + Nav2 per robot | `world`, `map`, `explore`, `slam_mode`, `lidar_type`, `slam_algo`, `enable_rgbd`, `collab_loop_closure`, `robot_count`, `robot_layout`, `robots_json`, `drive_type` (`diff`\|`mecanum`\|`ackermann`), `controller` (`dwb`\|`mppi`), `fleet_mgmt`, `rviz`, `headless` |
| `nav2.launch.py` | Nav2 only (attach to running Gazebo) | `map`, `world`, `use_sim_time` |
| `rmf_fleet.launch.py` | Open-RMF traffic scheduling on top of an already-running static-map fleet (see §11b) | `robot_count`, `robots`, `fleet_name`, `map_name`, `adapter_delay` |
| `gs_capture.launch.py` | Gazebo (headless) + the teleportable `gs_capture_rig` camera, no robot/nav stack (see §27) | `world_name` |
| `_common.py` | Not a launch file — shared helper module (world resolution, Gazebo/RSP/laser-filter/scan-quality-gate builders, nav2 params selection + multi-robot namespacing) imported by `slam_nav.launch.py` and `multi_robot.launch.py` | — |

## Quick Reference — Scripts

| Script | What it does | Key ROS params |
|---|---|---|
| `navigation.py` | Custom obstacle-avoidance FSM (no Nav2 needed) | `goal_x`, `goal_y`, `base_speed`, `obstacle_threshold` |
| `path_planning.py` | Standalone A* path planner (from `/map`, hardcoded fallback) | `map_topic`, `grid_size_x/y`, `resolution`, `safety_margin`, `start_x/y`, `goal_x/y` |
| `waypoint_nav.py` | Navigate through a sequence of waypoints via Nav2 | `waypoints_file`, `frame_id` |
| `frontier_explorer.py` | Autonomous map exploration via frontier detection + optional auto-save | `frontier_detector` (`wfd`\|`classic`\|`rrt`), `frontier_scorer`, `min_frontier_size`, `revisit_radius`, `poll_period`, `map_save_path`, `exploration_boundary`, `resume_session`, `session_state_path`, `info_gain_mode` (`ring`\|`fov`), `info_gain_fov`, `info_gain_max_depth` |
| `benchmark.py` | SLAM coverage / Nav2 goal / AMCL covariance benchmarks + offline `mode:=report` | `mode`, `label`, `duration_sec`, `out_dir`, `goals_file`, `inputs` |
| `benchmark_slam.sh` | Headless matrix over `slam_algo` values; wraps `benchmark.py` | env: `WORLD`, `DURATION_S`, `ALGOS`, `OUT_DIR` |
| `check_odometry.py` | Debug odometry data | — |
| `sim_preflight.py` | Read-only check before a sim/benchmark: free disk (FAIL <15 GB), MemAvailable (FAIL <3 GB), load (WARN >8), `rosbag2_py` import (use `/usr/bin/python3`), own `ROS_DOMAIN_ID`, leftover gz/rviz2/ros2 and installed ROS nodes on that domain (listed, never killed); exit 1 on FAIL | `python3 scripts/sim_preflight.py` |
| `nav2_doctor.py` | Why is the robot not moving? TF freeze / dead node / flapping-goal / zero-cmd_vel diagnosis (standalone: github.com/darshmenon/nav2_doctor) | `ros2 run rosnav_bot nav2_doctor.py --ns robot1` |
| `frontier_explorer.py` jump handling | Frontier clusters are **8-connected** (a diagonal depth-camera FOV edge only touches at cell corners; 4-connectivity shattered it into <5-cell fragments and the explorer declared 'exploration complete' at 5.8% explored). A `map->odom` step of >= `map_jump_cancel_m` (1 m) or `map_jump_cancel_deg` (20) cancels the active goal without blacklisting it — ORB-SLAM3 starts a new Atlas map after tracking loss and the whole map frame jumps (seen: 6.46 m / 67.6 deg); 0 disables | `-p map_jump_cancel_m:=1.0 -p map_jump_cancel_deg:=20.0` |
| `slam_doctor` (vendored in `tools/slam_doctor`, standalone: `~/slam_doctor`) | Runtime SLAM health for any backend: `map->odom` correction timeline (loop closures), `TRACKING_LOST/FLAP`, `MAP_STALL`, `JUMP_STORM/BIG_JUMP`, `DRIFT_HIGH`, camera `FEATURE_POOR/BLURRED/DARK` (`--image`), `--calibrate DIR` for your own camera. It found the ORB-SLAM3 tracking loss (score 50, 157 corrections, 24 tracker resumes) | `PYTHONPATH=src/rosnav_bot/tools/slam_doctor python3 -m slam_doctor.doctor --hints` |
| `sync_standalone_tools.sh` | Copies `nav2_fault_inject` + `nav_explore_eval` (and tests) from `~/<repo>` into `tools/` + `test/<repo>/`. Fault injection: `python3 -m nav2_fault_inject.cli run scenario.yaml --check` with `PYTHONPATH=src/rosnav_bot/tools/nav2_fault_inject` freezes nodes and asserts nav2_doctor flags each fault (`expect:`), exit 1 on FAIL. Live-verified on the maze sim: freezing `parameter_bridge` 6 s → `SCAN_STALE` seen in 2.9 s, healthy 1.9 s after resume | `scripts/sync_standalone_tools.sh` |
| `scan_quality_gate.py` | Find / reject malformed LaserScans before SLAM (see §12) | `mode` (`monitor`\|`gate`), `scan_in`, `scan_out`, `min_valid_ratio`, `min_valid_beams`, `max_nan_ratio` |
| `smoke_amr_matrix.sh` | Headless smoke of all five AMRs (diff/mecanum/ackermann/mir100/husky): topics + short drive (see §17b) | env: `WORLD`, `BOOT_WAIT_S`, `DRIVE_S`, `LOG_DIR` |
| `reset_pose.py` | Reset robot pose in simulation | `world_name`, `robot_name`, `reset_x/y/z/yaw` |
| `rmf_fleet_adapter.py` | Registers the fleet with Open-RMF, bridges RMF path commands to Nav2 (see §11b) | `--fleet-name`, `--map-name`, `--robots` |
| `rmf_submit_task.py` | Submits a patrol task to `rmf_task_dispatcher` to exercise traffic scheduling | `category`, `places`, `--rounds`, `--wait` |
| `obstacle_tracker.py` | Detects + tracks moving obstacles from `/scan`, with ellipse extent estimation (see §25) | `min_speed`, `cluster_radius`, `track_gate_dist`, `min_extent`, `extent_gain` |
| `pointcloud_to_scan.py` | Projects 3D `/points` → `/scan_raw` when `lidar_type:=3d` (fallback if `pointcloud_to_laserscan` not installed; see §12) | `min_height`, `max_height`, `range_min/max` |
| `dynamic_obstacle_driver.py` | Patrols a spawned `dynamic_obstacle` model back and forth (see §26) | `obstacle_name`, `axis`, `amplitude`, `speed` |
| `gs_capture.py` | Sweeps the `gs_capture_rig` camera through a waypoint grid, saves nerfstudio-format capture data (see §27) | `world_name`, `out_dir`, `centers_x/y`, `heights`, `yaw_steps`, `pitch_deg` |
| `gs_splat_to_pointcloud.py` | Not a ROS node — converts a `ns-export gaussian-splat` `.ply` to `(xyz, rgb, opacity)` `.npz` (see §27) | `argv`: ply path, out path, opacity thresh |
| `gs_view_pointcloud.py` | Publishes a converted splat `.npz` as a latched `PointCloud2` for viewing in RViz (see §27) | `npz_path`, `topic`, `frame_id` |
| `gs_mask_from_splat.py` | Not a ROS node — rasterizes a converted splat `.npz` into a Nav2 costmap-filter-mask (KeepoutFilter) PGM+YAML (see §28) | `argv`: `--npz`, `--out`, `--z-min/max`, `--dilate`, `--align-to` |
| `gs_train_keepout.sh` | Orchestrates capture → `ns-train` → export → keepout mask (see §28 / §35); `MASK_ONLY=1` skips train | env: `DATA_DIR`, `NPZ`, `OUT_MASK`, `MAX_ITERS`, `SKIP_CAPTURE` |
| `yolo_collect.py` | Saves RGB frames (+ empty labels) for YOLO fine-tuning (see §35) | `out_dir`, `max_frames`, `classes`, `split` |
| `yolo_train.py` | Not a ROS node — fine-tunes Ultralytics YOLO on `dataset.yaml` (see §35); `--smoke` for a synthetic 1-epoch dry run | `argv`: `--data`, `--model`, `--epochs`, `--smoke` |
| `train_ppo.py` | Not a ROS node — offline PPO on `ScanNavEnv` (map PGM raycast, no Gazebo; see §35) | `argv`: `--map`, `--timesteps`, `--out`, `--backend`, `--smoke` |
| `rl_policy_node.py` | Research `/cmd_vel` from a trained ScanNav policy (`.pt` or SB3 `.zip`; see §35) | `model_path`, `goal_x/y`, `scan_topic`, `odom_topic` |

---

## How to Source and Run

```bash
# Every new terminal needs this
source /opt/ros/humble/setup.bash           # or jazzy
source ~/rosnav/install/setup.bash

# Build after any changes
cd ~/rosnav
colcon build --symlink-install --packages-select rosnav_bot
```

Map selection behavior:
- If `map:=` is provided, that exact map is used.
- If `map:=` is empty, launch tries `<package_share>/maps/map_<world_name>.yaml` first.
- Legacy fallbacks still work (`~/rosnav/maps` and old root-level map files).

---

**RViz map plane vs wheels:** the map is drawn at `base_link` height (`odom -> base_link` is z = 0), i.e. through the wheel centres, so a map drawn in front of the robot cuts the wheels in half. All shipped `.rviz` configs set `Draw Behind: true` on the map displays. The Husky skin (`.glb`) does load in RViz (verified 2026-11-11: with the URDF colour changed to yellow the hull still rendered in the mesh's own material), but it renders as a plain box-like hull at the 0.55x scale, so it looks much less distinct than in Gazebo; MiR100 (`.stl`) is clearer. A converted `meshes/husky/visual_dae/` copy was tried and gave no visible difference.

**Explorer cold-start guard:** `frontier_explorer.py` keeps treating "no usable frontier" as a cold start until a goal has genuinely been reached (`_goals_reached`), not only until the first goal is sent. A fresh SLAM map (ORB-SLAM3 `map->odom` jump) used to cancel the first goal and end the run as "exploration complete" at 6%.

### RViz Map display GLSL link error (`indexed_8bit_image`)
`Vertex Program:rviz/glsl120/indexed_8bit_image.vert ... active samplers with a different type refer to the same texture image unit` is RViz's own shader (sampler2D + sampler1D palette on one unit), also under `LIBGL_ALWAYS_SOFTWARE=1`. All three Color Schemes (map/costmap/raw) only swap the palette and use that same program, so changing the scheme cannot avoid it.
Workaround (UNVERIFIED, written offline): the generated fleet config (`fleet_rviz_config(map_display='cloud')`, default; launch arg `rviz_map_display`) draws `/map` as two PointCloud2 displays fed by `scripts/occupancy_cloud.py`; `rviz_map_display:=map` restores the stock Map display. Costmap displays and the static `rviz/*.rviz` files still use the Map shader. If the map is blank with the error, use `cloud`; if it is shown despite the error, the log line is harmless.

## RViz Checklist — What to Verify

After launching any launch file, open RViz and add these displays:

| Display | Topic | What it confirms |
|---|---|---|
| Map | `/map` | Map is loaded and being published (single-SLAM / map_server) |
| Map | `/map_merged` | Multi-SLAM merge live (`slam_mode:=multi`) |
| Map | `/map_fused` | Scan-fusion layer live (`merge_scans:=true`) |
| RobotModel | — | URDF loaded, TF tree working |
| LaserScan | `/scan` | 2D lidar, or projected scan when `lidar_type:=3d` |
| PointCloud2 | `/points` | 3D lidar cloud (`lidar_type:=3d`) |
| PointCloud2 | `/camera/depth/points` | RGB-D depth cloud (`enable_rgbd:=true`) |
| PointCloud2 | `/cloud_map` | RTAB-Map assembled cloud (`slam_algo:=3d`\|`vslam`) |
| PointCloud2 | `/octomap_occupied_space` | OctoMap voxels (`octomap:=true`) |
| Image | `/camera/image_raw` | RGB / RGB-D color |
| Image | `/camera/depth/image_raw` | Depth image (`enable_rgbd` / `vslam`) |
| Pose | `/amcl_pose` | AMCL is localising the robot (only in `robot.launch.py`) |
| Path | `/plan` | Nav2 planner computed a path |
| Map | `/local_costmap/costmap` | Local obstacle avoidance active |
| MarkerArray | `/explore/frontiers` | Frontier candidates (`explorer:=explore_lite`\|`frontier`, `visualize`/`frontier_marker_topic`) |
| MarkerArray | `/exploration/frontiers` | Frontier debug markers (`explorer:=builtin`, multi-robot `frontier_coordinator` only — single-robot `frontier_explorer.py` does not publish markers) |

`bot.rviz` already includes Lidar3D, DepthCloud, CloudMap, Depth, and OctomapOccupied displays.

### RViz config per mode (`slam_nav.launch.py`)

`slam_nav.launch.py` no longer always opens `bot.rviz` — it picks a config from
`src/rosnav_bot/rviz/` based on the resolved mode:

| Condition | Config | Notes |
|---|---|---|
| `slam_algo` != `2d` (cartographer/3d/vslam/multisensor/cslam) | `vslam.rviz` | Camera/Depth images + point clouds on, no SlamToolboxPlugin panel |
| `slam:=true` (default, `slam_algo:=2d`) | `slam_explore.rviz` | SlamToolboxPlugin panel for start/stop/save-map controls, no Navigation 2 panel (see segfault note below); LaserScan, Global+Local Costmap, footprint, Global+Local Plan, and `/explore/frontiers` markers all on by default |
| `slam:=false` + camera/RGB-D enabled | `cam_nav.rviz` | Navigation 2 panel + Camera/Depth images, no SlamToolboxPlugin |
| `slam:=false`, no camera | `localization.rviz` | Navigation 2 panel, lidar-only (images/point clouds off) |
| `robot.launch.py` (generic) / `multi_robot.launch.py` single-robot mode | `bot.rviz` / `multi_robot.rviz` | "one for all" fallback — Navigation 2 panel, everything else on |

**Why split it:** rviz2's Ogre1 GL backend reliably segfaults on startup on
this box (`RenderWindowImpl::resize` → `XFree()`, confirmed with gdb) whenever
a config docks **both** the SlamToolboxPlugin panel and the Navigation 2 panel
at once — the dock-layout resize storm during startup races the GL context.
No `.rviz` file in this repo may combine them; `bot.rviz` and
`multi_robot.rviz` had this bug and were fixed by dropping SlamToolboxPlugin.
Also fixed: the LaserScan display's Topic QoS was `Reliability Policy:
Reliable`, but `/scan` (and `/robotN/scan`) publish Best Effort — RViz was
silently dropping the incompatible subscription and never drawing the scan.

Set **Fixed Frame** to `map` in RViz Global Options.

---

## Checking SLAM / Localization from Terminal

```bash
# Which mapper is running?
ros2 node list | grep -Ei 'slam_toolbox|cartographer|rtabmap'

# Is the map being published? (width/height should grow while mapping)
ros2 topic echo /map --once --field info

# IMU (Cartographer) / depth (vslam|multisensor)
ros2 topic hz /imu
ros2 topic hz /camera/depth/image_raw

# Is AMCL running and localising? (saved-map mode only — not live SLAM)
ros2 topic echo /amcl_pose

# Is the TF tree complete? (map → odom → base_link → laser_frame [/ imu_link])
ros2 run tf2_tools view_frames   # saves frames.pdf

# Is Nav2 active?
ros2 node list | grep -E "amcl|planner|controller|bt_navigator"

# Is the robot moving? (should show non-zero during navigation)
ros2 topic hz /cmd_vel_safe

# Are LaserScans clean enough for SLAM? (scan_gate is on by default in slam_nav)
ros2 topic hz /scan
ros2 run rosnav_bot scan_quality_gate.py --ros-args -p use_sim_time:=true
# expect rejected≈0%; non-zero reasons → empty_frame_id / too_few_valid / …

# Save map after SLAM mapping (world-aware naming)
ros2 run nav2_map_server map_saver_cli -f src/rosnav_bot/maps/map_hospital
ros2 run nav2_map_server map_saver_cli -f src/rosnav_bot/maps/map_obstacles

# Multi-SLAM / scan-fusion: pick the merged topic explicitly
ros2 run nav2_map_server map_saver_cli -t /map_merged -f src/rosnav_bot/maps/map_hospital
ros2 run rosnav_bot fleet_manager.py savemap src/rosnav_bot/maps/map_hospital  # auto-picks topic

# Compare SLAM backends headless (see §3 Benchmarking)
./src/rosnav_bot/scripts/benchmark_slam.sh

# Load custom waypoints
ros2 run rosnav_bot waypoint_nav.py --ros-args \
    -p waypoints_file:=~/rosnav/waypoints.yaml

# Run frontier exploration (slam_nav.launch.py must be active)
ros2 run rosnav_bot frontier_explorer.py

# Reset robot to origin
ros2 run rosnav_bot reset_pose.py --ros-args \
    -p world_name:=obstacles -p robot_name:=diff_drive
```

---

## 18. 3-Tier Autonomy Stack

The full stack is structured as three independent layers:

```
┌─────────────────────────────────────────┐
│  Mission Layer  — mission_server.py     │  High-level goals (patrol, goto, sequence)
│                                         │  Breaks goals into NavigateToPose calls
├─────────────────────────────────────────┤
│  Navigation Layer  — Nav2 BT + MPPI     │  Path planning, local control, recovery
│                                         │  Costmaps, planner, controller, BT
├─────────────────────────────────────────┤
│  Safety Layer  — collision_monitor.py   │  Independent scan watchdog
│                                         │  Overrides cmd_vel on obstacle detection
└─────────────────────────────────────────┘
```

Each layer is independent — the safety layer can stop the robot regardless of what the navigation or mission layer is doing.

---

## 19. Collision Monitor

`scripts/collision_monitor.py` is a standalone safety watchdog.

**How it works:**
1. Subscribes to `/scan` (LaserScan).
2. Checks the minimum range in a configurable forward FOV (default ±30°).
3. When `min_range < stop_distance` (default 0.30 m): publishes `Twist(0,0)` to `/cmd_vel` at 20 Hz, overriding Nav2.
4. When `min_range < slowdown_distance` (default 0.70 m): state = SLOWDOWN (relay mode only).
5. Publishes JSON state to `/collision_monitor/state`.

**Modes:**
- `watchdog` (default): publishes zero-vel override during STOP. Simple — no pipeline changes needed.
- `relay`: subscribes to `cmd_vel_nav`, scales or zeroes, publishes to `cmd_vel`. Requires controller remapping.

**Parameters:**

| Parameter | Default | Meaning |
|---|---|---|
| `robot_ns` | `''` | Namespace prefix (e.g. `robot1`) |
| `stop_distance` | `0.30` | m — publish zero vel |
| `slowdown_distance` | `0.70` | m — scale vel (relay mode) |
| `slowdown_factor` | `0.40` | Scale factor in slowdown zone |
| `front_angle_deg` | `60` | Total forward FOV to monitor |
| `watch_all_around` | `false` | Use 360° instead of forward FOV |
| `relay_mode` | `false` | Enable relay pipeline |

```bash
# Launch with slam_nav (safety:=true is default):
ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital safety:=true

# Or run standalone:
ros2 run rosnav_bot collision_monitor.py --ros-args \
    -p stop_distance:=0.35 -p watch_all_around:=true

# Monitor state:
ros2 topic echo /collision_monitor/state
```

**Velocity-scaled variant (Jazzy, opt-in, 2026-12-23):** `config/nav2_collision_monitor_velocity.yaml` uses Nav2's `velocity_polygon` so the stop/slow box depends on current speed (creep, cruise, rotate-in-place, reverse), which stops a slow robot beside a wall being halted by the box meant for 0.5 m/s.
Not the default and not referenced by any launch; starting boxes come from the repo's footprint and stop/slow distances. Checked only by `test/test_collision_monitor_velocity_yaml.py` (structure, no gaps/overlaps).
It has never run in Nav2 or Gazebo.

---

## 20. Mission Server

`scripts/mission_server.py` is the top-level mission execution daemon.

**How it works:**
1. Runs as a persistent ROS 2 node.
2. Subscribes to `/mission/execute` (std_msgs/String JSON).
3. Runs missions concurrently per robot instead of using one global active mission.
4. Sends `NavigateToPose` goals to the target robot's Nav2 stack.
5. Publishes current state to `/mission/state` (std_msgs/String JSON) at 1 Hz, one message per robot.

**Mission types:**

| Type | Behaviour |
|---|---|
| `patrol` | Loop through waypoints indefinitely |
| `sequence` | Visit waypoints once in order, then DONE |
| `goto` | Navigate to a single pose, then DONE |

**State machine:** `IDLE → NAVIGATING → DONE / FAILED`, with `RECOVERING` used for patrol retries.
Cancel with `action: cancel`:
- with `robot` set: cancels only that robot's mission
- with empty `robot`: cancels all tracked missions

```bash
# Start daemon:
ros2 run rosnav_bot mission_server.py

# Patrol robot1 through 3 waypoints:
ros2 run rosnav_bot mission_server.py patrol robot1 1,2,0 3,4,90 0,0,180

# Single goal:
ros2 run rosnav_bot mission_server.py goto robot1 3.0 -1.0 45

# Check all robots:
ros2 run rosnav_bot mission_server.py status

# Check just one robot:
ros2 run rosnav_bot mission_server.py status robot1

# Cancel:
ros2 run rosnav_bot mission_server.py cancel

# Via fleet_manager:
ros2 run rosnav_bot fleet_manager.py mission robot1 patrol 1,2,0 3,4,90
ros2 run rosnav_bot fleet_manager.py mission robot1 status
ros2 run rosnav_bot fleet_manager.py collision robot1
```

---

## 21. Velocity Smoother

`nav2_velocity_smoother` is a Nav2 lifecycle node that applies jerk-limiting to `cmd_vel`.

**Why it matters:**  
The MPPI controller outputs velocity commands that can change abruptly between ticks (10–20 Hz). Without smoothing, the robot's drivetrain receives step changes in velocity that cause:
- Wheel slip
- Mechanical stress
- Oscillation at high speeds

**How it works:**
1. Subscribes to `/cmd_vel` (raw controller output).
2. Applies configurable max acceleration (`max_accel`) and deceleration (`max_decel`) limits.
3. Publishes filtered velocity to `/cmd_vel_smoothed`.
4. `gz_bridge.yaml` also bridges `cmd_vel_smoothed → Gazebo /cmd_vel`, so the robot receives the smooth stream.

**Pipeline:**
```
MPPI Controller → /cmd_vel → velocity_smoother → /cmd_vel_smoothed → gz_bridge → Gazebo
```

**Key parameters** (in `nav2_params.yaml` under `velocity_smoother`):

| Parameter | Default | Meaning |
|---|---|---|
| `smoothing_frequency` | 20 Hz | Output rate |
| `max_velocity` | [1.0, 0.0, 2.5] | [vx, vy, wz] max m/s or rad/s |
| `max_accel` | [2.5, 0.0, 3.2] | [vx, vy, wz] max acceleration |
| `max_decel` | [-2.5, 0.0, -3.2] | [vx, vy, wz] max deceleration |
| `feedback` | OPEN_LOOP | OPEN_LOOP or CLOSED_LOOP (uses odom) |

Started automatically by `slam_nav.launch.py` 10 seconds after Nav2.

---

## 22. Custom Behavior Tree

`config/bt/navigate_w_recovery.xml` is a custom Nav2 Behavior Tree that replaces the default navigation BT.

**What a Behavior Tree is:**  
A BT is a tree of nodes that ticks top-down every cycle. Each node returns SUCCESS, FAILURE, or RUNNING. Nav2's bt_navigator runs your BT on every navigation goal.

**Node types used:**

| Node | Type | What it does |
|---|---|---|
| `RecoveryNode` | Decorator | Retries child N times before failing |
| `PipelineSequence` | Control | Runs children in parallel pipeline — stops all if one fails |
| `RateController` | Decorator | Throttles child to run at a fixed Hz |
| `ReactiveFallback` | Control | Re-ticks all children every tick; succeeds on first success |
| `RoundRobin` | Control | Tries next child each time it's called |
| `ComputePathToPose` | Action | Calls global planner |
| `FollowPath` | Action | Calls local controller (MPPI) |
| `ClearEntireCostmap` | Action | Service call to clear global or local costmap |
| `BackUp` | Action | Drives backward |
| `Spin` | Action | Rotates in place |
| `Wait` | Action | Pauses for N seconds |
| `GoalUpdated` | Condition | Succeeds if goal changed since last tick |

**Recovery sequence (this custom BT):**
```
NavigateToPose goal received
  └─ Retry up to 6 times:
       ├─ [Try] Plan + Follow path (replanning at 1 Hz)
       └─ [Recover] RoundRobin:
            1. BackUp 0.20m        — escape contact
            2. Spin 90°            — fresh scan data
            3. Clear both costmaps — force full replan
            4. Wait 3s             — let dynamic obstacles clear
```

Registered in `nav2_params.yaml`:
```yaml
bt_navigator:
  default_nav_to_pose_bt_xml: "<pkg_share>/config/bt/navigate_w_recovery.xml"
```

To revert to Nav2's built-in BT, set that value to `""`.

---

## 23. Coverage Path Planner

`scripts/coverage_planner.py` computes a **boustrophedon** (lawnmower) sweep path over the free space of the current map and executes it via Nav2's `FollowWaypoints`.

It is already **map-driven**: it subscribes to `/map` (`OccupancyGrid`), treats `grid == 0` as free, erodes by `robot_radius`, then sweeps. Hardcoded obstacles belong to the standalone A* demo (`path_planning.py`), not coverage.

**Algorithm:**
1. Receive `/map` (OccupancyGrid from SLAM or map_server).
2. Identify FREE cells (value = 0).
3. Erode free space by `robot_radius` to guarantee wall clearance.
4. Find bounding box of navigable region.
5. Sweep horizontal scan lines separated by `sweep_spacing` metres, alternating direction each line.
6. Emit one waypoint per `sweep_spacing` interval on each navigable line.
7. Optionally start the sweep at the corner nearest the robot. The `map` → `base_link` transform is awaited on a timer (`pose_timeout`) before planning: it cannot arrive while the map callback is blocked. Without it the planner warns, takes the largest free area and the default corner.
8. Send all waypoints to `FollowWaypoints` action server.

**Pattern:**
```
→ → → → → → → → →
                 ↓
← ← ← ← ← ← ← ←
↓
→ → → → → → → → →
```

**Parameters:**

| Parameter | Default | Meaning |
|---|---|---|
| `sweep_spacing` | 0.5 m | Distance between scan lines |
| `robot_radius` | 0.55 m | Waypoint clearance from walls: the footprint reaches 0.52 m from `base_link`, so smaller values put waypoints where the robot wedges while turning |
| `map_topic` | auto | `/map`; with `robot_ns`, whichever of `/<ns>/map` and `/map` arrives first (warns every 10 s while none has) |
| `start_from_robot` | true | Start nearest waypoint to robot pose |
| `pose_timeout` | 5.0 s | Longest wait for the robot pose before planning without it |
| `robot_ns` | `''` | Namespace (multi-robot): pose from `<ns>/base_link` on `/tf`, or from `/<ns>/tf`; goals use the map message's frame |

```bash
# Single robot coverage after mapping:
ros2 run rosnav_bot coverage_planner.py

# Tighter sweep (warehouse):
ros2 run rosnav_bot coverage_planner.py --ros-args -p sweep_spacing:=0.4

# Multi-robot:
ros2 run rosnav_bot coverage_planner.py --ros-args -p robot_ns:=robot2
```

---

## 24. Multi-Robot Task Allocator

`scripts/task_allocator.py` implements a Hungarian-assignment task allocator that sits above `mission_server.py`.

**How it works:**
1. Maintains a shared task queue — a list of `(x, y, yaw)` poses with IDs.
2. Discovers active robots from `/*/cmd_vel` topics (same as fleet_manager).
3. Subscribes to `/mission/state` to track which robots are IDLE/DONE.
4. Subscribes to `/<ns>/odom` to know each robot's current position.
5. Every 0.5 s: build a robot-task distance matrix and solve the minimum-total-cost assignment.
6. Sends `goto` missions to `/mission/execute` (consumed by mission_server daemon).
7. When mission_server reports DONE, marks the task complete.
8. When mission_server reports FAILED or IDLE, re-queues or fails the task based on retry count.

**Topics:**

| Topic | Direction | Content |
|---|---|---|
| `/task_queue/add` | in | JSON `{x, y, yaw, label}` — add task |
| `/task_queue/clear` | in | Any JSON — remove pending tasks |
| `/task_queue/state` | out | JSON queue + robot states at 2 Hz |
| `/mission/state` | in | Robot mission states (from mission_server) |
| `/mission/execute` | out | goto commands to mission_server |
| `/<ns>/odom` | in | Robot position for distance calculation |

**Task states:** `pending → assigned → done` or `failed`

```bash
# Start daemons (or launch `multi_robot.launch.py fleet_mgmt:=true`):
ros2 run rosnav_bot task_allocator.py

# Add tasks:
ros2 run rosnav_bot task_allocator.py add 2.0 1.5 0 pickup_A
ros2 run rosnav_bot task_allocator.py add 4.0 -1.0 90 dock_B
ros2 run rosnav_bot task_allocator.py add 0.0 3.0 180

# Monitor:
ros2 run rosnav_bot task_allocator.py status

# Or via fleet_manager:
ros2 run rosnav_bot fleet_manager.py tasks add 2.0 1.5 0 pickup_A
ros2 run rosnav_bot fleet_manager.py tasks status
ros2 run rosnav_bot fleet_manager.py tasks clear
```

---

## 25. Moving Obstacle Tracking (`obstacle_tracker.py`)

`scripts/obstacle_tracker.py` detects and tracks moving obstacles from `/scan` alone (no separate perception sensor) — useful for spotting other robots/people crossing a robot's path that the local costmap only sees as static occupied cells.

**Algorithm:**
1. Keep a rolling buffer of recent `LaserScan` messages.
2. Compare each ray's range now vs. `lookback` frames ago — a ray "closing" faster than `min_speed` marks an approaching surface.
3. Transform closing-ray endpoints to the map frame via TF, then single-linkage cluster them within `cluster_radius`.
4. Fit an **ellipse** to each cluster's point covariance (major/minor axis lengths + orientation) — this is the object's *extent*, distinct from its position.
5. Feed cluster centroids into a constant-velocity Kalman filter per track (position + velocity), while extent is smoothed separately via an exponential moving average (`extent_gain`), since the Kalman filter only models position/velocity.
6. Greedy nearest-centroid association gates clusters to existing tracks (`track_gate_dist`); unmatched clusters spawn new tracks; tracks with too many consecutive misses (`track_max_misses`) are dropped.

This is **extended object tracking**: unlike a plain centroid tracker, a track carries a size and heading estimate, not just a point. Ellipse orientation is only defined mod π (an ellipse looks the same rotated 180°), so smoothing resolves that ambiguity before blending — otherwise the angle would flip back and forth between adjacent frames.

**Published:**

| Topic | Content |
|---|---|
| `/obstacle_tracker/markers` | MarkerArray — CYLINDER per track sized to its ellipse extent (`scale.x/y` = major/minor axis, orientation = fitted angle), velocity arrow, id/speed label |
| `/obstacle_tracker/state` | `std_msgs/String` JSON: `id, x, y, vx, vy, speed, points, length, width, orientation` per track |

```bash
ros2 run rosnav_bot obstacle_tracker.py
ros2 run rosnav_bot obstacle_tracker.py --ros-args -p robot_ns:=robot1 -p min_speed:=0.05
ros2 topic echo /obstacle_tracker/state
```

## 26. Dynamic Obstacles (`dynamic_obstacle_driver.py`)

Prior to this, every world was static — nothing to actually feed [[obstacle_tracker.py]] (§25) or Nav2's dynamic-obstacle avoidance during a real run. `slam_nav.launch.py` and `multi_robot.launch.py` can now spawn one or more patrolling `dynamic_obstacle` models via the `dynamic_obstacles` launch arg (default `0`, opt-in).

**How it works:**
1. `models/dynamic_obstacle/model.sdf` — a 0.25m-radius, 0.6m-tall cylinder with the Gazebo `VelocityControl` plugin (`ignition::gazebo::systems::VelocityControl`), which sets the link's velocity directly each physics step (also cancelling gravity, so the obstacle doesn't fall).
2. `_common.spawn_dynamic_obstacle_node()` spawns it via `ros_gz_sim create -file` (unlike robots, it isn't spawned from a `robot_description` topic).
3. `_common.dynamic_obstacle_bridge_node()` bridges ROS `geometry_msgs/Twist` → Gazebo `gz.msgs.Twist` on `/model/<name>/cmd_vel`.
4. `scripts/dynamic_obstacle_driver.py` publishes to that bridge, oscillating the obstacle back and forth between `+-dynamic_obstacle_amplitude` metres along `dynamic_obstacle_axis`, reversing direction at each end (logged each time).

Each obstacle is named `dynamic_obstacle_<n>`, spaced 2m apart starting at `(dynamic_obstacle_x, dynamic_obstacle_y)`.

**Gotcha:** the `dynamic_obstacle_axis` arg takes `x_axis`/`y_axis`, not bare `x`/`y` — a ROS 2 `--params-file` is YAML 1.1, which parses unquoted `y`/`n` as booleans, so a bare `y` silently becomes the boolean `True` instead of the string `"y"`.

```bash
# Single robot, one obstacle patrolling +-3m along y in the maze
ros2 launch rosnav_bot slam_nav.launch.py world_name:=maze dynamic_obstacles:=1

# Multi-robot SLAM, two obstacles patrolling along x at 0.6 m/s
ros2 launch rosnav_bot multi_robot.launch.py dynamic_obstacles:=2 \
    dynamic_obstacle_axis:=x_axis dynamic_obstacle_speed:=0.6

# Watch obstacle_tracker.py pick it up
ros2 run rosnav_bot obstacle_tracker.py
ros2 topic echo /obstacle_tracker/state
```

**Avoidance was purely reactive** before §26.1 below: the moving obstacle was only ever seen through the live LaserScan → costmap `obstacle_layer`, so Nav2 replanned after the fact, same as for any static obstacle it hadn't seen yet. `obstacle_tracker.py`'s Kalman-filtered position/velocity tracks were logged/visualized but never fed into the costmap or planner.

### 26.1 Closing the loop: predictive avoidance (`dynamic_obstacle_predictor.py`, 2026-09-09)

`dynamic_obstacle_predictor.py` subscribes to `obstacle_tracker.py`'s `/obstacle_tracker/state` track feed, projects each track forward along its velocity (`predict_horizon_s`/`predict_steps`), and publishes a `nav_msgs/OccupancyGrid` mask marking each track's current footprint *and* its projected path — reusing the same "node publishes the mask directly, no `map_server`" trick `camera_terrain_speed_mask.py` (§37) already uses. Wired into both costmaps as a new `dynobs_keepout_filter` (`nav2_costmap_2d::KeepoutFilter`, `config/dynamic_obstacle_filter.yaml`) alongside the existing `gs_keepout_filter`/`gs_speed_filter` — inert (empty mask) until `dynamic_obstacles:=N>0` starts the whole chain (`obstacle_tracker.py` → `dynamic_obstacle_predictor.py` → `dynobs_costmap_filter_info_server` → `lifecycle_manager_dynobs`), started via the existing `dynamic_obstacles` arg, no new launch arg needed.

**Two real bugs found getting `obstacle_tracker.py` to actually work, both only visible once this feature made someone finally look at its output instead of just its code:**

1. **QoS mismatch (silent, zero data ever delivered).** `obstacle_tracker.py` subscribed to `/scan` with rclpy's default RELIABLE QoS; Gazebo's `/scan` bridge publishes BEST_EFFORT. An incompatible-QoS mismatch doesn't error — it just delivers nothing, forever, with no exception and no log line beyond `New publisher discovered on topic '/scan', offering incompatible QoS`. This node had therefore never been exercised against real scan data since it was written — every earlier "verified" claim about it was necessarily visualization/logic testing only. Fixed with `qos_profile_sensor_data` (BEST_EFFORT).

2. **No ego-motion compensation (only found because bug #1 was fixed).** The detector flagged a ray as an "approaching obstacle" whenever its raw range shrank between frames — with no correction for the robot's own motion. The instant real scan data started flowing during an actual `explore_lite` run, this aliased the robot's own translation/rotation onto every wall it drove toward: up to 9 simultaneous phantom tracks scattered meters apart, from 1 real obstacle in the world.

   Fix history (two dead ends before the working approach, all found live 2026-09-09):
   - `map -> base_link` TF at each scan's exact timestamp: correct frame in principle, but `map` (via SLAM/AMCL) updates far less often than the scan rate and consistently lagged behind each scan's own stamp (`Lookup would require extrapolation into the future` on nearly every callback) — starved the node of *any* detections, real or spurious.
   - `odom -> base_link` TF at each scan's exact timestamp: odom updates much faster than map, but still threw the same extrapolation error intermittently for gaps under 100ms — ordinary inter-process delivery jitter between the scan and TF pipelines is enough to break an exact-timestamp `lookup_transform`, since its `timeout` *waits* for data up to a future stamp rather than tolerating a small mismatch.
   - **What works:** subscribe to `/odom` directly, buffer `(stamp, x, y, cos_yaw, sin_yaw)` samples, and pick whichever buffered sample is *nearest* each scan's timestamp — a plain Python `min()` over already-received messages, no wait/extrapolation semantics to fail. The single `map <- odom` offset needed to publish in the map frame is still a live TF lookup, but only ever at "latest" (this node's original single-lookup style, which never had an extrapolation problem).

**Known limitation, not yet resolved (2026-09-09):** even with both bugs fixed plus added `min_cluster_points` (reject single/few-ray noise clusters) and `max_range` (6.0m default — ignore rays too far out to matter for local-costmap avoidance anyway) hardening, a ~90s headless `explore_lite` run still accumulated 6-9 simultaneous phantom tracks by the end, against 1 real obstacle. The pattern (false tracks concentrated at longer range, apparent speed roughly proportional to distance) points to nearest-timestamp odom matching accumulating yaw error under load — a small rotation-rate misestimate produces a large apparent tangential velocity far away but almost none nearby — likely worsened by this being a shared, loaded machine. Proper odom interpolation between the two bracketing samples (instead of nearest-match) is the most likely next step, untried so far.

**Given this, `dynobs_keepout_filter` should be treated as experimental, not production-safe path-blocking** — it only ever runs when `dynamic_obstacles:=N>0` is explicitly set (default `0`, same as before), so it can't affect a run that doesn't ask for it, but a long run *with* it enabled can currently paint spurious no-go zones. Fine for demoing "the wiring exists end-to-end" (confirmed live: both costmaps load `/dynobs/keepout_info` and `/dynobs/keepout_mask`, and a genuinely accelerating real obstacle is tracked correctly early in a run), not yet fine for actually trusting the avoidance it produces on a long run.

**NavFn `use_astar` bug found via this feature (2026-09-09):** a headless `slam_nav.launch.py world_name:=maze explore:=true dynamic_obstacles:=1` run hit `planner_server: Failed to create a plan from potential when a legal potential was found` — a known upstream NavFn quirk where Dijkstra-mode's (`use_astar: false`) flood-fill potential field can produce a "legal" boundary value near the current costmap edge that the gradient-descent path trace then fails to walk back from, aborting the plan and cascading into a `behavior_server` recovery loop. Fixed by flipping `use_astar: true` (goal-directed A*, avoids the flood-fill plateau case, also faster) in every `NavfnPlanner` `GridBased` block: `nav2_params.yaml`, `nav2_params_mppi.yaml`, `nav2_params_rpp.yaml`, `nav2_params_mecanum.yaml`, `nav2_multirobot_params.yaml`, `nav2_multirobot_params_jazzy.yaml`. Re-verified live: same scenario, same 90s window, no more empty-path aborts. (`nav2_params_ackermann.yaml`/`nav2_params_mecanum_jazzy.yaml`/`nav2_params_jazzy.yaml` already use `SmacPlannerHybrid`, unaffected.)

## 27. Gaussian Splatting Capture Rig (`gs_capture.py`)

Feasibility-spike tool for turning any world into a [3D Gaussian Splatting](https://docs.nerf.studio/nerfology/methods/splat.html) training set — no robot, no COLMAP structure-from-motion needed, since poses come straight from Gazebo ground truth.

**How it works:**
1. `models/gs_capture_rig/model.sdf` — a static, geometry-free camera-only model (no visual/collision mesh, so it can't occlude the scene or itself), spawned standalone via `gs_capture.launch.py` (Gazebo server headless + rig spawn + a dedicated `gs_capture_bridge.yaml` bridge — separate from the main nav/robot bridge since a capture run has no robot, lidar, or `cmd_vel`).
2. `scripts/gs_capture.py` sweeps a grid of `(x, y, z, yaw, pitch)` waypoints (positions × heights × pitches × a full yaw sweep at each), teleporting the rig via the `/world/<world>/set_pose` Gazebo service — physics doesn't fight the placement since the model is `static`.
3. After each teleport it waits `SETTLE_TIME_S` (0.35s) for the renderer to catch up, then waits for a *fresh* frame (timestamped after the teleport, not a stale one already in flight) before saving. Near-uniform (low-stddev) frames get dropped — usually means the rig teleported inside geometry.
4. Saves `<out_dir>/images/frame_%05d.png` + `<out_dir>/transforms.json` in nerfstudio-data format (`OPENCV` camera model, per-frame 4×4 pose matrices), ready for `ns-train splatfacto --data <out_dir>` in a nerfstudio venv.

**Gotcha:** Gazebo's camera-sensor local frame is X-forward/Y-left/Z-up (confirmed empirically — identity orientation renders looking down +X, not +Z, i.e. NOT the usual Z-forward optical convention). `gs_capture.py` computes rig orientation directly in that body frame, then remaps to nerfstudio's OpenGL/NeRF convention (X-right, Y-up, Z-back) only when writing `transforms.json`.

```bash
# Bring up Gazebo + the rig (headless, no robot/nav stack)
ros2 launch rosnav_bot gs_capture.launch.py world_name:=cafe

# Run the capture sweep (default grid tuned to cafe.world's furniture layout)
ros2 run rosnav_bot gs_capture.py --ros-args \
    -p world_name:=cafe -p out_dir:=/home/asimov/gs_data/cafe

# Train (separate nerfstudio venv, e.g. ~/venvs/nerfstudio)
source ~/venvs/nerfstudio/bin/activate
ns-train splatfacto --data /home/asimov/gs_data/cafe --pipeline.model.random-init True nerfstudio-data

# View the trained splat
ns-viewer --load-config outputs/.../splatfacto/<timestamp>/config.yml   # → http://localhost:7007
```

`--pipeline.model.random-init True` is needed because this pipeline has no COLMAP sparse point cloud to seed the Gaussians from — splatfacto falls back to random initialization instead.

**True splat render (`scripts/gs_render_view.py`, 2026-11-08):** renders the exported `.ply` with the real gsplat rasterizer (anisotropic Gaussians, opacity blending) — run it with the nerfstudio venv's Python (the system gsplat has no CUDA toolkit). `--transforms cafe/transforms.json --dataparser <run>/dataparser_transforms.json --frame N` renders from an exact training camera. Cafe splat (30k steps, 384 views, random init): `images/gs_render_vs_gazebo.png` shows Gazebo training frames (left) against splat renders (right) — floor, walls, windows and kitchen match well; thin objects (table legs) and ceiling/wall edges are weak, and free orbit cameras away from the training poses turn into floaters. More steps would not fix that; more eye-height views and a depth-seeded init would. `--walkthrough STEP [--side-by-side]` renders every STEP-th training camera into an animated GIF (`images/gs_render_walkthrough.gif`: Gazebo frame left, splat render right).

**Viewing in RViz instead of the nerfstudio browser viewer:** `ns-viewer`'s live web viewer competes with an in-progress `ns-train` for the same GPU, so it can get stuck on a broken preview while training is still running (fine once training is finished, though). As an alternative — RViz has no Gaussian-Splat renderer, but a splat's Gaussian centers can be shown as a colored `PointCloud2`, which RViz displays natively:
1. `scripts/gs_splat_to_pointcloud.py` (run inside the nerfstudio venv, needs `plyfile`) — reads a `ns-export gaussian-splat` `.ply`, converts each Gaussian's spherical-harmonics DC color term to RGB (`0.5 + 0.28209479177387814 * f_dc`), filters by opacity, writes `(xyz, rgb, opacity)` to a `.npz`. **Pass `--dataparser-transform <dataparser_transforms.json>`** — see §29b, this is required to get true-world-meter coordinates.
2. `scripts/gs_view_pointcloud.py` — a ROS 2 node (run in the normal ROS environment, not the nerfstudio venv) that loads that `.npz` and publishes it as a latched (`TRANSIENT_LOCAL`) `sensor_msgs/PointCloud2` on `/gs_capture/splat_points`, RGB packed PCL-style (uint8 r/g/b packed into the float32 `rgb` field).
3. `rviz/gs_capture.rviz` — minimal, Fixed Frame `world`, just the capture-rig `Image` feed + splat `PointCloud2`. `rviz/gs_overview.rviz` (§29) is the fuller config — Fixed Frame `map`, adds SLAM map, keepout/speed costmap, robot model, 3D lidar, semantic markers, and camera alongside the splat cloud, so the splat can be viewed against a live running sim instead of standalone.

This shows the reconstruction as discrete colored dots (no soft Gaussian blending/alpha), not photoreal like the nerfstudio viewer — good enough to sanity-check shape and color at a glance without leaving RViz.

## 28. GS Costmap Keepout Filter (`gs_mask_from_splat.py`)

First real Nav2 integration for the Gaussian-Splatting spike (§27) — turns a trained splat into a Nav2 **KeepoutFilter** costmap layer, the "GS as costmap layer" path from the GS-navigation integration plan: enrich free-space, not the planner/controller. `planner_server`/`controller_server`/MPPI/DWB are untouched; GS only ever contributes cost, never `cmd_vel`.

**Pipeline:** `splat.ply` (nerfstudio venv) → `gs_splat_to_pointcloud.py` → `.npz` → `gs_mask_from_splat.py` (plain ROS env, no venv) → Nav2 costmap-filter-mask (`.pgm` + `.yaml`, same trinary format as a normal `map_server` map: 0=occupied/black, 254=free/white) → `filter_mask_server` + `costmap_filter_info_server` → `keepout_filter` plugin on `local_costmap`/`global_costmap`.

**One-shot orchestrator:** `scripts/gs_train_keepout.sh` chains §27 capture → `ns-train splatfacto` → `ns-export` → `gs_splat_to_pointcloud.py` → `gs_mask_from_splat.py`. Skip training with an existing npz:

```bash
MASK_ONLY=1 NPZ=$HOME/gs_data/cafe_points_final.npz \
  bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe
# full train (needs Gazebo + ~/venvs/nerfstudio):
# bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe
```

**`gs_mask_from_splat.py`:**
- Height-band filters Gaussian centers (default `z ∈ [0.05, 2.0]`, matching the `obstacle_layer`/`VoxelLayer` `min/max_obstacle_height` already used in `nav2_params.yaml`), rasterizes the XY footprint to occupied cells, dilates a couple of cells to absorb splat noise.
- `--align-to <existing map.yaml>` inherits that map's resolution/origin/size for pixel-exact overlay with a real SLAM map's `static_layer` (e.g. `maps/map_hospital.yaml`); omit it to auto-fit a bounding box + margin instead.
- No coordinate-frame correction beyond the height band — rasterizes whatever xyz the `.npz` carries, same "good enough for a spike" convention `gs_view_pointcloud.py` already uses. Mask quality is only as good as the underlying splat training (see §27's `gs_capture.py` coordinate gotcha).

```bash
python3 src/rosnav_bot/scripts/gs_splat_to_pointcloud.py splat_export/splat.ply cafe_points.npz \
    --dataparser-transform outputs/.../splatfacto/<timestamp>/dataparser_transforms.json  # nerfstudio venv, see §29b
ros2 run rosnav_bot gs_mask_from_splat.py \
    --npz cafe_points.npz --out src/rosnav_bot/maps/gs_keepout_cafe.yaml \
    --align-to src/rosnav_bot/maps/map_hospital.yaml   # or omit for auto-fit bbox
```

**Nav2 wiring:**
- `config/gs_keepout_filter.yaml` — params for `filter_mask_server` (a `nav2_map_server::MapServer` instance, just serving the mask instead of the main map, on `/gs/keepout_filter_mask`) and `costmap_filter_info_server` (publishes `/gs/costmap_filter_info`, `type: 0` = Keepout).
- `nav2_params*.yaml` (all 6 variants — humble/jazzy × default/mecanum/ackermann/mppi) and both `nav2_multirobot_params*.yaml` templates always list a `keepout_filter` (`nav2_costmap_2d::KeepoutFilter`) plugin on both costmaps, pointed at `/gs/costmap_filter_info` — safe by default since the plugin is inert until that topic is actually published. `filter_info_topic` is an absolute (leading-`/`) topic name, so `_common.namespace_nav2_params()` leaves it alone — one shared publisher covers every `robotN` namespace.
- `slam_nav.launch.py gs_keepout_mask:=<mask.yaml>` (default `''` = disabled) starts `filter_mask_server` + `costmap_filter_info_server` + a dedicated `lifecycle_manager_gs_keepout` (autostart) 9s after nav2 comes up.
- `multi_robot.launch.py gs_keepout_mask:=<mask.yaml>` does the same, but only **once** for the whole fleet (not per-robot) — every robot's namespaced costmaps subscribe to the same shared `/gs/costmap_filter_info`.

**Verified (2026-08-20):**
- Exported a real (if undertrained — 999-step smoke-test checkpoint) `cafe` splat via `ns-export gaussian-splat` and ran it through the full script — output PGM/YAML is well-formed but ~50% "occupied" since the checkpoint hadn't converged (splatfacto default budget in this spike's config was only 1000 steps); this is a training-data-quality issue, not a pipeline bug.
- Ran `slam_nav.launch.py world_name:=hospital slam:=false gs_keepout_mask:=<synthetic aligned mask>` headless — log confirms `filter_mask_server`/`costmap_filter_info_server` configure+activate and bond to `lifecycle_manager_gs_keepout`, and both `local_costmap` and `global_costmap` log `Initialized plugin "keepout_filter"`.
- Ran `multi_robot.launch.py world:=hospital explore:=false robot_count:=2 gs_keepout_mask:=<same mask>` headless — one `filter_mask_server`/`costmap_filter_info_server` pair started (not two), and both `robot1.local_costmap`/`robot1.global_costmap` and `robot2.local_costmap`/`robot2.global_costmap` independently logged `Initialized plugin "keepout_filter"`, confirming the fleet-wide-shared-topic design works. Clean process exit both times, no lingering PIDs.
- A real end-to-end demo (visible keepout dent in `/global_costmap/costmap`) needs a properly-converged splat — this session's checkpoint wasn't trained long enough for that.

---

## 29. GS Semantic Fusion (`gs_semantic_fusion.py`)

Second GS-navigation integration, built on the same converged `cafe` splat as §28: lifts `yolo_detector.py`'s 2D image detections into real 3D map-frame positions/extents by projecting the splat point cloud through the camera, instead of the flat-ground-plane assumption ROADMAP_CONCEPTS.md's plain "Semantic costmap layer from YOLO detections" idea would need. This is the perception/labeling half of a Splat-Nav-style fusion — **not** wired into a live Nav2 costmap filter yet (the existing `gs_keepout_filter.yaml` pipeline is a static, offline-generated mask; feeding live per-frame semantic regions into it would need a mutable `filter_mask_server`, left as follow-up).

**How it works:** for each `Detection2DArray` from `yolo_detector.py`, look up the `map` → camera-optical-frame TF at the detection's timestamp, coarse-crop the splat point cloud by range from the camera (cheap vectorized pass, keeps per-frame cost low even at ~500k+ points), project the survivors through the camera intrinsics (`sensor_msgs/CameraInfo`'s `k` matrix, standard pinhole/optical convention — the URDF's `camera_optical_frame` is a distinct child link from `camera_link` specifically to give ROS the standard x-right/y-down/z-forward convention regardless of Gazebo's native sensor-frame convention, same pattern as the lidar), and keep whichever splat points land inside each detection's 2D bbox. The matched points' map-frame median + robust (90th-percentile) extent become a `visualization_msgs/MarkerArray` (a colored `CUBE` + `TEXT_VIEW_FACING` label per detection) on `gs_semantic/markers`.

```bash
# enable_yolo:=true is required — gs_semantic_fusion has nothing to fuse without it
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe enable_yolo:=true enable_camera:=true \
  gs_semantic_npz:=/home/asimov/gs_data/cafe_points_clean2.npz
```
In RViz: add a `MarkerArray` display on `gs_semantic/markers`.

**Verified (2026-08-21):** ran the full projection pipeline against the real converged `cafe` splat (583592 points post scale-filter, see §28) and a live TF tree from a running `slam_nav.launch.py world_name:=cafe` — a synthetic full-frame `Detection2DArray` (bypassing YOLO, see below) correctly resolved to map=(0.81, 0.04, 0.12) with extent (1.91, 1.52, 0.84)m from 24211 matched splat points, and published a well-formed `MarkerArray` (`DELETEALL` + `CUBE` + `TEXT_VIEW_FACING`) confirmed via `ros2 topic echo`.

**Known limitation, not a pipeline bug:** `yolov8n.pt` (COCO-trained on real photos) detects nothing in the `cafe` world's low-poly stylized furniture (single-leg pedestal tables, flat-shaded) even down to `confidence:=0.15` — a real sim-to-real domain gap for this asset style, not specific to this node. The mechanical fusion pipeline (TF → projection → bbox filter → marker) is verified correct via the synthetic-detection test above; an actual end-to-end "YOLO sees a chair → 3D marker appears" demo needs either a more photorealistic world/asset set or a fine-tuned detector. §35-A's `yolo_auto_label_cafe.yaml` mode is built to close this for the **`table`** class specifically (auto-labeled from `cafe.world`'s known table poses, no manual annotation) — see §35-A for current status (mechanism verified, an actual fine-tuned model not yet trained). `chair` stays unclosed either way, since cafe's chairs are baked into the opaque `model://Cafe` mesh with no separate per-object pose to auto-label from.

---

## 29b. GS Coordinate Scale Bug (`--dataparser-transform`)

Real bug, found by eyeballing the splat next to the robot model in `rviz/gs_overview.rviz` (§29) and it looking implausibly small — not caught by any automated check in §28-29, since those verified geometry/logic *shape* (masks rasterize, markers publish) without an independent ground-truth distance to check absolute scale against.

**Root cause:** `ns-train` normalizes camera poses into a roughly unit-scale training space (`camera_utils.auto_orient_and_center_poses` then `poses[:, :3, 3] *= scale_factor`, saved as `dataparser_transforms.json`: `X_train = scale * (R @ X_world + t)`). Confirmed by reading nerfstudio's own exporter source directly (`nerfstudio/scripts/exporter.py`, `ExportGaussianSplat.main`): `positions = model.means.cpu().numpy()` — the exported `.ply` is the model's raw internal (training-space) Gaussian positions, with **no inverse transform applied**. Every `.ply` this repo has exported this session was in that squashed space, off by `scale` (0.2222 observed on the real `cafe` capture — the whole scene came out ~4.5x too small vs. true Gazebo-world meters).

**Blast radius:** every GS-derived artifact built on an uncorrected npz this session was undersized by the same factor relative to the robot/map TF frames it's meant to align with — §28's keepout masks, §29's semantic-fusion 3D positions, §30's speed masks, §32's merge tool, §34's relocalization check. None of those are wrong in *logic* (the projection/rasterization math is correct), just in absolute scale, since they all operate purely on whatever xyz the npz carries.

**Fix:** `gs_splat_to_pointcloud.py` now takes `--dataparser-transform <path to dataparser_transforms.json>` (from the training output dir, `outputs/.../splatfacto/<timestamp>/`) and applies the inverse: `X_world = R^T @ (X_train / scale - t)`. Also corrects the `max_scale` floater-filter threshold (§29 body text) by the same factor, since Gaussian extent is a length quantity in the same squashed space. Omitting the flag still works (backward compatible) but prints a stderr warning and leaves xyz in training-space, matching this session's prior (buggy) behavior — every example command in this doc and the README has been updated to pass it.

**Verified (2026-08-21):** re-exported the real converged `cafe` splat with the flag — bbox grew from (11.1m, 12.0m, 7.5m) to (58.1m, 59.6m, 51.1m) span, ~4.5-5.2x per axis (roughly consistent with `1/scale = 4.5`; not exactly uniform since the pre-correction bbox included floater outliers at the extremes, not a clean scale reference). Re-launched `rviz/gs_overview.rviz` against a live sim with the corrected npz — splat geometry now sits at plausible, consistent scale next to the `RobotModel` and TF frames (screenshot: `images/gs_overview_3d_lidar.png`).

**Not done:** the *committed* example command outputs (§28/§30's demonstrated mask percentages, §29's marker centroid/extent numbers) were generated before this fix and are now stale by the same ~4.5x factor — left as-is rather than mass-edited, since re-verifying every downstream number would mean re-running the full pipeline again; treat those specific figures as illustrating the *mechanism*, not current absolute scale.

---

## 30. GS Speed Costmap Filter (`gs_speed_mask_from_splat.py`)

> **Correction (2026-11-26):** the speed mask this section describes was written inverted, so its slow-down strengths were wrong, and the earlier verification only showed that Nav2 received the mask. See §48.

Density-graded sibling of §28's binary `KeepoutFilter`: `gs_speed_mask_from_splat.py` rasterizes the same per-cell Gaussian COUNT grid `gs_mask_from_splat.py` uses, but instead of thresholding to occupied/free, linearly maps count → a 0-100 mask value (0 = empty cell, 100 = at/above `--dense-percentile`) written with `mode: scale` (not `trinary`). A `nav2_costmap_2d::SpeedFilter` (`type: 1`) plugin reads it and slows the robot through sparse/hazy splat regions instead of refusing to enter them outright, while still forcing a near-stop through the densest (most likely solid) cells — useful when a `KeepoutFilter`'s all-or-nothing cutoff is too blunt (e.g. splat noise near a real doorway shouldn't hard-block it).

**Wiring:** `config/gs_speed_filter.yaml` configures two nodes — `gs_speed_filter_mask_server` (serves the mask on `/gs/speed_filter_mask`) and `gs_speed_costmap_filter_info_server` (publishes `/gs/speed_filter_info`, `type: 1`, `base: 100.0`/`multiplier: -1.0` so mask value 0→100% speed and 100→0% speed). Deliberately distinct node names from §28's `filter_mask_server`/`costmap_filter_info_server` so both filters can run simultaneously without a name collision. `nav2_params*.yaml` (all 8 variants: humble/jazzy × default/mecanum/ackermann/mppi × single/multirobot) list a `speed_filter` plugin alongside `keepout_filter` on both costmaps, pointed at `/gs/speed_filter_info` — inert until that topic is actually published, same safe-by-default pattern as §28. `slam_nav.launch.py gs_speed_mask:=<mask.yaml>` starts the two filter nodes + a dedicated `lifecycle_manager_gs_speed`.

**Real bug hit and fixed during this build:** a ROS 2 node-parameters YAML file is silently ignored if its top-level key doesn't match the actual launched node's name (no error — the node just runs on pure defaults). `gs_speed_filter.yaml` initially kept §28's key names (`filter_mask_server:`/`costmap_filter_info_server:`) while the launch file (correctly) gave the nodes distinct names to avoid colliding with a simultaneously-running keepout filter — so none of the file's params applied, and the mask server defaulted to `topic_name: "map"`, i.e. a **second publisher on the real SLAM `/map` topic**. Fixed by renaming the YAML's top-level keys to match the actual node names. Caught by checking `ros2 param get /gs_speed_filter_mask_server topic_name` live rather than trusting that "no launch errors" meant it was wired correctly.

**Verified (2026-08-21):** ran `gs_speed_mask_from_splat.py` against the real converged+floater-filtered `cafe` splat (§28/§29's `cafe_points_clean2.npz`, same `--xy-crop` as the keepout mask) — 3.1% of cells fully restricted, mean mask value 8.1/100, visibly graded (not a hard blob) when rendered. Launched `slam_nav.launch.py world_name:=cafe gs_speed_mask:=<that mask>` headless on an isolated `ROS_DOMAIN_ID` — after the yaml-key fix, `ros2 param get` confirmed both nodes picked up the real config (`topic_name=/gs/speed_filter_mask`, `filter_info_topic=/gs/speed_filter_info`, `type=1`), and both `local_costmap` and `global_costmap` logged `SpeedFilter: Received filter info` and `SpeedFilter: Received filter mask`.

---

## 31. GS Mask as a Static-Layer Prior (`map_override`)

A `gs_mask_from_splat.py` KeepoutFilter mask (§28) is already a plain Nav2 map — trinary PGM+YAML, same format `map_server`/`static_layer` expect — so instead of only *subtracting* space via a filter overlay, it can seed nav-on-map mode (`slam:=false`) directly as a GS-derived floor-plan prior, letting Nav2 navigate with global structure from one offline splat flythrough before the robot has mapped anything itself with lidar.

`slam_nav.launch.py` previously had no way to point nav-on-map mode at an arbitrary map file — `map_yaml` was always auto-resolved to `maps/map_<world_name>.yaml`. Added a `map_override:=<path>` launch arg (default `''`) that takes priority over the auto-resolved path when set:

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe slam:=false \
  map_override:=src/rosnav_bot/maps/gs_keepout_cafe_final.yaml
```

**Not yet live-verified** (static-verified only — `py_compile` + a full offline `LaunchDescription` build both pass; the 2-line resolution change — `map_override` if set, else the existing `_resolve_map_yaml()` call — is low-risk, unlike §30's filter-info wiring, which is why it wasn't prioritized for a live Gazebo run on an already heavily-loaded shared machine this session). Follow-up: launch it for real and confirm `map_server` loads the GS mask and Nav2 plans against it before any SLAM/AMCL correction.

---

## 32. Multi-Splat Merging (`gs_merge_splats.py`)

Extends the "one shared `/gs/costmap_filter_info` topic covers every `robotN` namespace" design `multi_robot.launch.py`'s `gs_keepout_mask` already uses (§28) upstream to the splat data itself: `gs_merge_splats.py` concatenates several `splat_points.npz` files (e.g. one per robot, or one per capture session covering a different room) into a single merged npz that `gs_mask_from_splat.py`/`gs_speed_mask_from_splat.py`/`gs_semantic_fusion.py` can all consume unchanged.

Common case needs no registration: multiple `gs_capture.py` runs against the *same* Gazebo world already share one absolute coordinate frame (see §27's coordinate-convention note), so their npz files can just be concatenated directly. For a capture that used its own independent frame, `--transform X Y Z YAW_DEG` (paired positionally with the preceding `--npz`) applies a rigid translation + yaw-about-Z before merging.

```bash
ros2 run rosnav_bot gs_merge_splats.py \
    --npz robot1_lobby.npz --npz robot2_kitchen.npz --transform 8.5 -2.0 0 90 \
    --out merged_facility.npz
```

**Known limitation:** overlapping Gaussians where two captures see the same physical area are not deduplicated — left as-is since downstream density-threshold rasterization already tolerates overlap fine (it counts per-cell, so overlap just adds count); a raw merged point count in an overlap region just isn't independently meaningful.

**Verified (2026-08-21):** merged the real `cafe` splat with a translated+rotated copy of itself (`--transform 20 0 0 90`) — output point count was exactly the sum of both inputs (1167184 = 583592×2), and the transformed copy's X range shifted to the expected ~20-26m band, confirming the transform math and the `--npz`/`--transform` positional-pairing argparse logic both work correctly.

---

## 33. Capture View-Planning (`gs_suggest_capture_waypoints.py`)

Closes the GS↔navigation loop in the other direction from §28-32 (which all use a splat to improve navigation): use what SLAM has already mapped to suggest where `gs_capture.py`'s *next* orbit sweep should point, so the splat grows to cover what the robot has actually explored instead of staying fixed to one manually-chosen capture area.

Reads a saved Nav2 map (`map_saver_cli` output) and, optionally, an existing splat's npz to know what's already covered (grid-approximated: a free cell counts as covered if it's within `--cover-radius` of any covered-npz point, checked via a 3×3 bin neighborhood rather than an O(n·m) distance query). Remaining uncovered free cells are grid-binned into clusters (`--cell-size`); each cluster's centroid, ranked by cluster size, becomes a suggested capture waypoint.

```bash
ros2 run rosnav_bot gs_suggest_capture_waypoints.py \
    --map src/rosnav_bot/maps/map_cafe.yaml \
    --covered-npz /home/asimov/gs_data/cafe_points_clean2.npz \
    --cell-size 2.0 --top-n 6
```

**Known limitation:** `gs_capture.py`'s `centers_x`/`centers_y` parameters form a *cartesian grid* (`[(x, y) for x in centers_x for y in centers_y]`), not an arbitrary waypoint list — so scattered cluster centroids from an irregular uncovered region don't collapse cleanly into that parameterization. This script prints the suggested `(x, y)` points directly; turning each into an actual capture pass currently means running `gs_capture.py` once per point (single-element `centers_x`/`centers_y` each time), or extending `gs_capture.py` to accept an explicit waypoint list — not attempted here.

**Verified (2026-08-21):** two checks. (1) Cross-world sanity check (`map_hospital.yaml` vs. the unrelated `cafe` splat) ran without error but wasn't semantically meaningful — different physical spaces that happen to both be centered near the same absolute coordinates, so "coverage" there is coincidental, not real. (2) Self-consistent check — used `gs_keepout_cafe_final.yaml` (§28, itself derived from `cafe_points_clean2.npz`) as `--map` against that *same* npz as `--covered-npz`: 93.6% of the mask's own free space was correctly recognized as already covered, with the uncovered fringe (~6.4%) landing exactly at `gs_mask_from_splat.py`'s own 1.0m auto-fit-bbox margin (no real data there by construction) — confirms the coverage-detection grid logic is doing the right computation, not just returning plausible-looking noise.

---

## 34. GS Relocalization Confidence Check (`gs_relocalization_check.py`)

A coarse, cheap localization-confidence signal from the splat, layered on top of the geometric one RTAB-Map/AMCL already provide: at the robot's current estimated pose, project the splat's own point *colors* through the camera (same TF + intrinsics projection as §29's `gs_semantic_fusion.py`) into a low-res (`--grid-bins`² ) color grid, and compare it against the live camera frame downsampled to the same grid. If the pose estimate is right, average color per region should roughly agree; a bad pose (drift, kidnapped robot, bad loop closure) desyncs them.

**Deliberately not** full photometric splat rendering — a real Splat-Nav-style render-and-compare needs the actual differentiable Gaussian rasterizer (gsplat/nerfstudio's rendering pipeline) running live inside a ROS node, a much heavier GPU/dependency lift than this spike takes on. This is a coarse proxy — binned average point color vs. binned average pixel color, nothing photoreal — and its output (`gs_reloc/color_error`, `gs_reloc/coverage`) is meant as a soft signal to log/monitor, not something wired into gating actual localization; no such consumer exists.

```bash
ros2 run rosnav_bot gs_relocalization_check.py --ros-args \
    -p use_sim_time:=true -p npz_path:=/home/asimov/gs_data/cafe_points_clean2.npz
```

**Verified (2026-08-21):** ran live against the real converged `cafe` splat and a running `slam_nav.launch.py world_name:=cafe` sim — stable output across multiple cycles: `color_error=41.0/255` (~16%, plausible given Gazebo's flat-shaded low-poly rendering vs. the splat's training-blended colors won't match pixel-perfectly), `coverage=0.99` (254/256 grid bins had splat points to compare, i.e. the splat's capture footprint covers almost the whole camera view from this pose). Check-interval grew from ~2s to ~20s over the run — real-time-factor slowdown from several *other* concurrent Gazebo instances competing for the same GPU/CPU on this shared machine (confirmed via `ROS_DOMAIN_ID` isolation checks — several unrelated sessions were running simultaneously), not a bug in this node.

---

## 35. AI Training Pipelines (YOLO · GS keepout · RL)

Classic SLAM Toolbox / AMCL / Nav2+MPPI stay **tuned, not neural-net trained**. These three add-ons are where actual model training lands — perception weights, a splat used as cost, and a research local planner. They do not replace the core stack.

### A — YOLO fine-tune (`yolo_collect.py` / `yolo_train.py`)

Closes the §13 / §29 domain gap: collect sim RGB, annotate in YOLO format (`class cx cy w h` normalized), fine-tune Ultralytics, point `yolo_detector.py` at `best.pt`.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe enable_camera:=true
ros2 run rosnav_bot yolo_collect.py --ros-args \
    -p out_dir:=$HOME/yolo_data/cafe -p max_frames:=200 -p classes:=chair,table
# annotate labels/train/*.txt (empty files = background), then:
python3 src/rosnav_bot/scripts/yolo_train.py \
    --data $HOME/yolo_data/cafe/dataset.yaml --epochs 50
# smoke (no Gazebo / no labels):
python3 src/rosnav_bot/scripts/yolo_train.py --smoke

ros2 launch rosnav_bot slam_nav.launch.py enable_yolo:=true \
    yolo_model:=runs/detect/rosnav_yolo/weights/best.pt
```

`yolo_collect.py` writes `dataset.yaml` + `images/{train,val}` / `labels/{train,val}`. Collect a second pass with `-p split:=val` for a real validation split (smoke mode synthesizes both).

**Verified (2026-08-21):** `--smoke` built a tiny synthetic 2-class set and completed 1 epoch on CPU; weights landed under `runs/detect/_smoke/weights/best.pt`.

**Auto-labeling (no manual annotation) for `cafe`'s tables:** `yolo_collect.py`'s `auto_label_config` param (see `config/yolo_auto_label_cafe.yaml`) projects each of cafe's 5 known-pose `table1..table5` 3D AABBs into every captured frame via TF + camera intrinsics — same projection convention as `gs_semantic_fusion.py` — and writes real YOLO labels instead of empty ones. Only `table` is covered this way; `chair`/other cafe furniture is baked into the opaque `model://Cafe` mesh with no separate pose to auto-label from.

Two real bugs surfaced while building this:
1. **Degenerate boxes at near-camera crossings.** Projecting only the AABB corners still in front of the camera (`z > 0.1`) and taking their 2D hull is wrong when *some but not all* 8 corners cross the near plane — the hull of the survivors can stretch across most of the frame (confirmed visually: a thin sliver box spanning ~90% of image height that didn't correspond to anything in the rendered image). Fixed by requiring *all 8* corners in front before accepting a box — a strictly stricter, monotonic tightening (can only shrink the accept set, never introduce a wrong box).
2. **`map` frame is the wrong frame for static ground-truth coordinates.** `slam_toolbox`'s `map` frame is an active *estimate* it keeps re-correcting via scan matching — confirmed empirically by solving the world→map rigid transform from live data twice a few minutes apart in the same run: the same solve implied `table1` was at two different map-frame positions ~0.9m/~23° apart. A frame that drifts mid-session can't hold a hardcoded object list. Fixed by using **`odom`** instead (`-p map_frame:=odom`) — fixed at launch, no active re-estimation, only (much smaller) wheel-odometry integration error. `yolo_auto_label_cafe.yaml`'s coordinates were produced by solving the exact world↔odom rigid transform from one live sample (odom-frame `base_link` TF vs `gz topic -e -t /world/cafe/pose/info` ground truth) right after launch, before wheel drift could accumulate — see the YAML's header comment for the derivation. This is specific to cafe's default spawn; re-solve if `spawn_x/y/yaw` are overridden.

**Status (2026-08-21):** both fixes are verified analytically (a hand-built synthetic camera pose reproduced the correct sign/scale conventions; the odom-frame transform was checked live and correctly clips off-screen tables to zero-width rather than a degenerate box) and partially verified live (individual frames showed correct clip-to-edge behavior for out-of-view tables). Not yet confirmed: a rendered overlay of an actual in-view, non-empty-label frame using the corrected odom-frame config — two capture attempts happened to have frontier exploration wander to other parts of the cafe (the kitchen/counter area) rather than the table row during the capture window, a matter of exploration timing/luck rather than a code issue. Re-running the capture for longer, or driving toward the table row first, should get a confirmable frame — left as a follow-up before actually fine-tuning on this dataset.

### B — GS train → keepout (`gs_train_keepout.sh`)

Orchestrates §27 → nerfstudio `splatfacto` → §28 mask in one script. Env knobs: `DATA_DIR`, `NS_VENV` (default `~/venvs/nerfstudio`), `OUT_MASK`, `MAX_ITERS`, `SKIP_CAPTURE`, `ALIGN_TO`, `DENSITY_PERCENTILE`.

```bash
# mask only (existing npz — no GPU train):
MASK_ONLY=1 NPZ=$HOME/gs_data/cafe_points_final.npz \
    OUT_MASK=src/rosnav_bot/maps/gs_keepout_cafe.yaml \
    bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe

# then:
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe \
    gs_keepout_mask:=src/rosnav_bot/maps/gs_keepout_cafe.yaml
```

**Verified (2026-08-21):** `MASK_ONLY=1` on `cafe_points_final.npz` wrote a well-formed keepout PGM/YAML (~5.6% cells occupied at density-percentile 90). Full `ns-train` path is the same script without `MASK_ONLY` (long GPU job; not re-run in that smoke).

### C — RL local planner (`rosnav_bot/rl` + `train_ppo.py` + `rl_policy_node.py`)

Research controller from docs/ROADMAP_CONCEPTS.md ("learned local planner"): train offline on a static Nav2 occupancy map with raycast LiDAR — **no Gazebo in the train loop** — then deploy as a `/cmd_vel` source. Observation = downsampled scan (`n_beams`, default 36, normalized by `max_range`) + goal `(dx, dy, dyaw)` in the robot frame; action = `[v, w]` in `[-1, 1]` scaled by `v_max`/`w_max`.

| Piece | Role |
|---|---|
| `rosnav_bot/rl/scan_nav_env.py` | Gymnasium env: load PGM+YAML, unicycle dynamics, progress/collision reward |
| `rosnav_bot/rl/policy.py` | Small continuous Actor–Critic (PyTorch) |
| `scripts/train_ppo.py` | PPO loop; default `--backend torch` (pure PyTorch). `--backend sb3` optional if stable-baselines3 works on your stack |
| `scripts/rl_policy_node.py` | Loads `.pt` (or SB3 `.zip`), subscribes `/scan` + `/odom` (+ `/goal_pose`), publishes `/cmd_vel` |

```bash
python3 src/rosnav_bot/scripts/train_ppo.py --smoke
python3 src/rosnav_bot/scripts/train_ppo.py \
    --map src/rosnav_bot/maps/map_maze.yaml --timesteps 200000 --out runs/rl/ppo_maze

# with robot up — disable / remap Nav2's controller when testing this node
ros2 run rosnav_bot rl_policy_node.py --ros-args \
    -p model_path:=runs/rl/ppo_maze/ppo_scan_nav.pt \
    -p goal_x:=2.0 -p goal_y:=1.0
```

Not for production nav — benchmark against MPPI in `maze`, blog/demo angle. Live Gazebo-as-Gym wrapper is still optional follow-up (ROADMAP); the PGM raycast env is deliberately enough to train and deploy the same observation layout.

**Verified (2026-08-21):** `--smoke` (2048 steps, `map_maze.yaml`, `--backend torch`) saved `runs/rl/_smoke/ppo_scan_nav.pt`; deterministic forward pass loads and infers. On this machine `stable-baselines3` `PPO(...)` segfaults during construction (Torch 2.12+cu130 interaction) — hence the pure-torch default; use `--backend sb3` only where SB3 is known-good.

### D — Learned frontier scorer (`rosnav_bot/rl/frontier_env.py` + `frontier_policy.py` + `train_frontier_ppo.py`)

`frontier_explorer.py`'s `frontier_scorer` param already picks the best candidate frontier by a hand-tuned formula (`nearest | weighted | utility`) over per-candidate features (`distance`, `size_m`, `info_gain`, `clearance`). `frontier_scorer:=learned` replaces that formula with a small trained network scoring the same features — same detector, same Nav2 goal-sending, same recovery/suspicious-frontier filtering; only *how a candidate's score is computed* changes.

| Piece | Role |
|---|---|
| `rosnav_bot/rl/frontier_env.py` | `FrontierSelectEnv`: offline Gymnasium env, loads a saved PGM+YAML, semi-MDP (one step = pick a frontier, "travel" there, reveal a scan) |
| `rosnav_bot/rl/frontier_policy.py` | `FrontierScorer`: per-candidate MLP (Deep-Sets style — no cross-candidate attention), masked-Categorical policy + pooled value head |
| `scripts/train_frontier_ppo.py` | PPO loop (mirrors `train_ppo.py`), rotates across several saved maps per run for cross-layout generalization |
| `scripts/map_consistency.py` | Ground-truth-free map score (scans with no tf/odom sample within `--max-tf-age`, default 1 s, are skipped): replays a bag's `/scan` + pose (`--pose-source tf\|odom`) against a saved map, reports endpoint-to-wall distance, 1/2-cell consistency, share in known-free cells and per-10 s buckets (drift), and wall errors from ray-casting each beam (shift x/y, inflation, random spread, wall thickness; shift/inflation are `n/a` when the walls seen face only one way); `--min-consistency` gates. Tests: `test/test_map_consistency.py` |
| `scripts/rosnav_report.py` | One report card per bag: path, stalls (commanded but not moving), odometry drift against ground truth, map growth, scan agreement and wall errors (against `--map` or the bag's last `/map`), `slam_score` with `--world`/`--spawn`, and a ranked "look at first" list of times. Sections without their topic are left out. No doctor findings yet. Tests: `test/test_rosnav_report.py` |

```bash
python3 src/rosnav_bot/scripts/train_frontier_ppo.py --smoke
python3 src/rosnav_bot/scripts/train_frontier_ppo.py \
    --maps src/rosnav_bot/maps/map_maze.yaml src/rosnav_bot/maps/map_house_builtin.yaml \
           src/rosnav_bot/maps/map_bench_room_small.yaml src/rosnav_bot/maps/map_corridor.yaml \
    --timesteps 200000 --out runs/rl/ppo_frontier

ros2 launch rosnav_bot slam_nav.launch.py world_name:=house explore:=true \
    explorer:=builtin frontier_scorer:=learned \
    learned_model_path:=runs/rl/ppo_frontier/ppo_frontier.pt
```

Deliberately per-candidate-independent scoring (no cross-attention over the whole candidate set, unlike some published architectures for this problem): it lets `frontier_explorer.py` call the exact same forward pass inside its existing `_best_frontier()` loop, one candidate at a time, with zero restructuring — argmax over independent logits reproduces the trained policy's greedy action exactly, since softmax is monotonic per-logit.

`frontier_env.py`'s per-step frontier distance is straight-line, not true path distance — a deliberate cheap approximation for the training signal (the real path-distance BFS used to dominate per-step cost as the known region grew across an episode). The live-deployed `frontier_explorer.py` is unaffected — it still filters candidates by real Nav2/costmap path distance before any scorer (hand-tuned or learned) ever sees them.

Three real bugs surfaced building this:
1. **BFS-relaxation blowup.** An early version of the training env's path-distance BFS used Bellman-Ford-style relaxation (`if d < dist[n]: update`) instead of visited-once BFS. With `dist` stored as `float32`, ulp-level rounding noise between equal-length alternate paths in a densely-cyclic open grid re-triggered updates combinatorially — confirmed millions of spurious pushes hanging a single call on a 14k-cell region. Fixed by switching to single-visit BFS (mark visited on first discovery, never re-relax), which is both correct for uniform edge weights and immune to float noise by construction.
2. **All-invalid action mask → NaN.** A spawn whose sensor sweep covers its whole (small, enclosed) starting pocket can have zero frontiers right at `reset()`. That produced an all-`False` action mask, which reaches `Categorical(logits=all -inf)` in `frontier_policy.py` → NaN loss. Fixed with a bounded reset-retry (resample spawn) in the env, plus a belt-and-suspenders check in the training loop that never calls the policy on an empty mask.
3. **O(known-area) per-step cost.** Recomputing full-grid path distance every step made each step slower as the known region grew across an episode — fine early in an episode, prohibitively slow by the end (bug #1's fix alone wasn't enough for training throughput). Replaced with the straight-line approximation described above.

**Verified (2026-09-11):** `--smoke` (2048 steps, `map_maze.yaml`) saved `runs/rl/_smoke_frontier/ppo_frontier.pt`; `test/test_frontier_env.py` (reset-mask, step-latency, and shape regression tests for the three bugs above) passes. Live: `explorer:=builtin frontier_scorer:=learned` on `house` with the `--smoke` checkpoint loaded correctly, picked real network-scored frontiers (`scorer=learned score=...` in the log), and Nav2 accepted/reached goals — reached 55.9% coverage before Nav2 couldn't path to the remaining candidates (a pre-existing planner/frontier-reachability edge case, not specific to this scorer) and correctly reported exploration complete. Map saved as `maps/map_house_learned_smoke.pgm/yaml`. This checkpoint is a pipeline-validation smoke run, not a trained result — a longer run across more maps/timesteps is the natural next step before treating its coverage numbers as a real comparison entrant.

---

**Offline policy benchmark (2026-11-20)** — `scripts/bench_frontier_policies.py` (policies in
`rosnav_bot/rl/frontier_policies.py`, tests in `test/test_frontier_policies.py`) runs 9 selection
policies + the trained `ppo_frontier_v2` scorer on `FrontierSelectEnv`, 12 paired episodes
(same spawn seeds) per map, 150-step cap, 95% bootstrap CIs. Full tables/CIs/paired diffs:
`images/frontier_bench/results.md` (sensor 3.5 m), `results_sensor1.5.md` (1.5 m), charts alongside.
Means (sensor 3.5 m; steps-to-90% / path-to-90% m; all policies end at >=0.995 coverage):

| policy | cafe | hospital | maze | obstacles |
|---|---|---|---|---|
| nearest | 6.8 / 24 | 26.8 / 99 | 15.8 / 57 | 1.8 / 6 |
| live (utility, hyst, suspicious, cooldown) | 6.8 / 23 | 26.8 / 96 | 15.9 / 59 | 1.8 / 6 |
| max_gain | 5.2 / 19 | 22.2 / 88 | 12.7 / 48 | 1.4 / 5 |
| gain/dist | 5.2 / 18 | 22.4 / 87 | 12.8 / 49 | 1.4 / 5 |
| cost_aware (gain / (1 + d + 1.5*turn + 3*backtrack)) | 5.4 / 20 | 21.5 / 78 | 12.4 / 44 | 1.4 / 5 |
| learned (ppo_frontier_v2) | 5.5 / 21 | 21.8 / 81 | 13.4 / 49 | 1.5 / 5 |
| random | 7.1 / 28 | 26.7 / 101 | 16.1 / 62 | 1.7 / 6 |

Verdict. (1) The live heuristic is statistically indistinguishable from `nearest` and `random`
in steps-to-90% on every map: with `potential_scale=3`, `-3*d` swamps `gain_scale*size_m`, so it
behaves as nearest-first; hysteresis, the suspicious penalty and the cooldown changed nothing
(`live-no-hyst` is bit-identical to `live`; the env has no wall leaks or failed goals to
trigger them, so this is "untested here", not "proven useless"). (2) Every gain-aware policy
(`max_gain`, `gain/dist` at any weight 0.5-2, `cost_aware`, `learned`) beats live on steps by
20-25% on cafe/hospital/maze (all CIs exclude 0); the weight sweep is within noise of each
other. (3) `cost_aware` is the only one that also wins on path-to-90% in the large maps
(hospital -18 m, maze -15 m vs live, CIs exclude 0), and it ties or slightly beats the learned
scorer, so the learned net adds nothing over the hand-written turn-cost rule. In cafe its
path win is within noise. (4) Obstacles is a ceiling case (done in 1-2 hops): within noise.
(5) With a short 1.5 m sensor, gain-aware policies still win on steps (-11 to -19 on
hospital/maze, hospital also +4-5 points final coverage inside 150 steps) but path-to-90% is
within noise of live on every map, and live has the shortest total path (it never backtracks to
chase far gain). Caveats: env hop distance is straight-line, there is no Nav2 time/goal overhead
and no real failure/stall behaviour; "steps" are goal hops, so the steps win is only worth
as much as one Nav2 goal costs in sim. Adoption (not applied; `frontier_explorer.py`
untouched): the closest existing config is `frontier_scorer:=weighted` with a lower distance weight
(e.g. `explorer_params:='{"distance_weight":0.5,"info_gain_weight":3.0}'`), but that is a
linear `gain - d` score, not the ratio `gain/(1+d)` benchmarked here, so it is untested; the turn/backtrack term of `cost_aware` has no existing param and
would need a new one. Validate in sim before changing the default.

## 36. Terrain-Friction Speed Costmap (`multi_terrain_robot_diff`)

> **Correction (2026-11-26):** the speed mask this section describes was written inverted, so its slow-down strengths were wrong, and the earlier verification only showed that Nav2 received the mask. See §48. The friction mask also placed zones in world coordinates although the map is spawn-relative; regenerate it with `--spawn -9.2 0`.

The robot's only obstacle sensor is a 2D lidar — range only, no terrain semantics — so
"multi-terrain navigation" has to get its cost signal from somewhere else. This section
covers a friction-based one built entirely on infrastructure that already existed for
Gaussian Splatting (§28/§30): the `nav2_costmap_2d::SpeedFilter`/`KeepoutFilter` plugins,
`filter_mask_server`/`costmap_filter_info_server` wiring, and `gs_speed_mask:=<path>` /
`gs_keepout_mask:=<path>` launch args on `slam_nav.launch.py` are all generic — any Nav2
map-format mask works, not just a splat-derived one. No new Nav2 plugin was needed.

### The world (`worlds/multi_terrain_robot_diff.world`)

4 static zones on a shared floor plane, each an SDF box with its own `<surface><friction>`
`<ode><mu>` and a distinct color so the zones are visually obvious in Gazebo/RViz:

| Model name | Friction (`mu`) | Color |
|---|---|---|
| `terrain_flat_concrete` | 1.2 | grey |
| `terrain_wide_asphalt` | 1.1 | dark grey |
| `terrain_gravel_rough` | 0.9 | tan |
| `terrain_low_friction_tile` | 0.25 | blue |

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff explore:=true drive_type:=diff
ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff explore:=true drive_type:=mecanum
ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff explore:=true drive_type:=ackermann safety:=true controller:=mppi
```

**Verified (2026-08-26):** headless launch (`explore:=true headless:=true rviz:=false`,
isolated `ROS_DOMAIN_ID`) spawned cleanly (baked-world mode, no SDF/URDF warnings beyond
the usual benign `gz_frame_id` ones already seen on every world), SLAM/Nav2/frontier came
up, and `explore_lite` ran to `All frontiers traversed/tried out, stopping.` with no
lingering process on that domain after teardown. A static map was then saved via
`map_saver_cli` to `maps/map_multi_terrain_robot_diff.pgm/.yaml` (+ PNG render) so
`explore:=false` static-map mode works on this world too, matching every other
benchmark world's convention.

Not touched by this section: `worlds/multi_terrain.world` (a different, older world) has
a stale comment referencing `stand_go2_gz.py` — a script that only exists in the separate
`~/quadruped-dog-rl` project, not this repo. Pre-existing oddity, left alone.

### Static mask (`gen_terrain_speed_mask.py`)

Parses the `terrain_*` model blocks straight out of the world SDF (name, `<pose>`, box
`<size>`, `<surface><friction><ode><mu>`) and rasterizes them into a Nav2
costmap-filter-mask, using the *same* linear convention `gs_speed_filter.yaml` already
expects (`base: 100.0`, `multiplier: -1.0`): `mu >= --full-speed-mu` (default 1.2) → mask
value 0 (100% speed), `mu <= --min-speed-mu` (default 0.25) → mask value 100 (near-stop),
linear in between. Cells outside every zone are left at 0 — this mask only ever slows the
robot down, never blocks it outright (that's `gs_keepout_mask`/`KeepoutFilter`).

```bash
ros2 run rosnav_bot gen_terrain_speed_mask.py \
    --world src/rosnav_bot/worlds/multi_terrain_robot_diff.world \
    --align-to src/rosnav_bot/maps/map_multi_terrain_robot_diff.yaml \
    --out src/rosnav_bot/maps/terrain_speed_multi_terrain_robot_diff.yaml

ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff explore:=true \
    gs_speed_mask:=src/rosnav_bot/maps/terrain_speed_multi_terrain_robot_diff.yaml
```

No new launch arg, no new Nav2 plugin, no new `costmap_filter_info_server` — this reuses
§30's existing `gs_speed_mask:=<path>` wiring unchanged; the script just produces a
friction-derived mask instead of a splat-density one.

`--align-to` an existing saved map (recommended, as above) means the mask only covers
cells the robot actually explored — `terrain_flat_concrete` fell entirely outside
`map_multi_terrain_robot_diff`'s explored bounds in the reference run below, but since
concrete's mask value is 0 (full speed) anyway, an unexplored cell defaulting to the
mask's edge value is indistinguishable from correct coverage there. Without `--align-to`,
the script auto-fits a bbox around the zones themselves instead.

**Verified (2026-08-26):** ran `gen_terrain_speed_mask.py` against the real world file
aligned to the saved map — output: `terrain_gravel_rough` mu=0.9 → value 31.6 (68%
speed), `terrain_low_friction_tile` mu=0.25 → value 100.0 (0%/near-stop),
`terrain_wide_asphalt` mu=1.1 → value 10.5 (89% speed), `terrain_flat_concrete` mu=1.2 →
value 0.0 (100% speed, 0 cells — outside explored bounds, see above); 41.6% of cells fell
inside a zone. Launched `slam_nav.launch.py world_name:=multi_terrain_robot_diff
explore:=true gs_speed_mask:=<that mask>` headless on an isolated `ROS_DOMAIN_ID` — both
`local_costmap` and `global_costmap` logged `SpeedFilter: Received filter info from
/gs/speed_filter_info topic.` and `SpeedFilter: Received filter mask from
/gs/speed_filter_mask topic.`, confirming the friction-derived mask loads through the
existing filter pipeline exactly like a splat-derived one. Clean teardown, no lingering
process on that domain afterward.

**Note:** `explore:=false` (AMCL/pre-built-map mode) is a separate axis from `slam:=false`
on `slam_nav.launch.py` — `explore:=false` alone only disables the frontier explorer node
and leaves `slam_toolbox` (SLAM mode) running; it does *not* switch to AMCL + static
`map_server`. Discovered while testing this section (the run never got the real `/map`
loaded and `local_costmap` spun forever on `Timed out waiting for transform from
base_link to odom`) — unrelated to the terrain mask, reproduces with `gs_speed_mask`
unset too. Use `slam:=false` for pre-built-map/AMCL mode, as README §2 already documents.

---

## 37. Live Camera Terrain Speed Overlay (`camera_terrain_speed_mask.py`)

§36's mask is baked from the world file's ground-truth friction — accurate for this one
benchmark world, but nothing the robot could produce on a world it doesn't have SDF
access to. This section is the live counterpart: a node that turns the robot's own RGB-D
camera into the SpeedFilter mask source at runtime, reusing the exact same Nav2 wiring
(`nav2_costmap_2d::SpeedFilter`, `costmap_filter_info_server`, `base=100`/`multiplier=-1`)
— no new Nav2 plugin here either.

**Heuristic, not classification:** there's no ground-truth terrain label at runtime, only
depth geometry. `camera_terrain_speed_mask.py` unprojects the depth image into 3D points
via pinhole intrinsics (vectorized numpy over a downsampled pixel grid — `--stride`,
default 8 — not a per-point Python loop, since a 1280x960 depth frame is too large to
iterate one pixel at a time every publish cycle), transforms them into `base_link` via TF,
keeps points in a thin height band near the ground (`--ground-z-min/--ground-z-max` —
this robot has no calibrated ground-clearance spec, so the band is a generous heuristic),
and uses per-cell Z variance as the roughness proxy: flat → low variance → full speed;
uneven/rough → high variance → near-stop (`--smooth-variance`/`--rough-variance`
thresholds). Binning uses the same `np.add.at` count/sum/sum-of-squares accumulation
trick §30's `gs_speed_mask_from_splat.py` uses for density, just for variance instead.

Publishes `nav_msgs/OccupancyGrid` directly to `/gs/speed_filter_mask` (TRANSIENT_LOCAL,
matching map_server's latched publish) at `--publish-period` Hz (default 1.0) — no
PGM/YAML round-trip, no `map_server`. The grid is small (`--grid-ahead`/`--grid-behind`/
`--grid-width`, default 3.5m x 3.0m) and re-centered on the robot's map-frame pose each
cycle; cells outside it are simply absent from the message, the same graceful
"unrestricted where there's no data" behavior §36 relies on for unexplored zones.

**Wiring:** `slam_nav.launch.py terrain_live_camera:=true` forces `enable_rgbd:=true`
(same pattern `slam_algo:=vslam` already uses) and takes priority over a static
`gs_speed_mask` file if both are set — it starts `camera_terrain_speed_mask.py` +
`gs_speed_costmap_filter_info_server` (the type/base/multiplier config is source-agnostic,
reused unchanged from §30's `gs_speed_filter.yaml`) but skips the static
`gs_speed_filter_mask_server`/`map_server`, since the node publishes the mask itself.

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=multi_terrain_robot_diff \
    explore:=true terrain_live_camera:=true
```

**Verified (2026-08-26):** launched headless on an isolated `ROS_DOMAIN_ID` (`enable_rgbd`
auto-forced true, confirmed in the startup log). `camera_terrain_speed_mask.py` came up
clean, and both `local_costmap` and `global_costmap` logged `SpeedFilter: Received filter
info from /gs/speed_filter_info topic.` and `SpeedFilter: Received filter mask from
/gs/speed_filter_mask topic.` — `ros2 topic echo /gs/speed_filter_mask --field info`
confirmed a live 35x30 grid @ 0.10 m/cell, origin tracking near the robot's pose, matching
the configured `grid_ahead=3.0/grid_behind=0.5/grid_width=3.0` geometry. One transient
`TF lookup failed: Lookup would require extrapolation into the future` warning occurred
once during the run (throttled to 5s, self-recovered next cycle, does not repeat) —
normal minor clock/timing skew between the depth image and TF buffer under load on this
shared machine, not a bug; the node's TF lookup is already wrapped in a try/except that
just skips that one publish cycle. No crash, no repeated warnings, clean teardown.

**Real bug hit and fixed while building this:** both new scripts
(`gen_terrain_speed_mask.py`, `camera_terrain_speed_mask.py`) were written without the
executable bit — `ros2 launch` failed with `executable '...' not found on the libexec
directory` even though the CMakeLists `install(PROGRAMS ...)` entry and the built
`--symlink-install` symlink were both correct, because `ros2 pkg executables` (and
`ros2 run`/launch's `Node` action) filter by the file's `+x` permission, not just its
presence. Fixed with `chmod +x` on both scripts — no rebuild needed since
`--symlink-install` symlinks straight to the source file, so the permission fix took
effect immediately.

**Not attempted:** validating the roughness heuristic actually tracks the SDF friction
zones (e.g. confirming variance is measurably higher over `terrain_gravel_rough` than
`terrain_flat_concrete` in this world) — Gazebo's simple flat-box terrain zones have no
real geometric texture for a depth camera to see (they're SDF friction properties, not
height variation), so this heuristic has nothing to key off of *in this specific world*.
It's built for terrain with actual surface irregularity (uneven ground, rubble, grass) —
follow-up would be adding real height-noise geometry to a zone, or testing against a
world with genuine unevenness, to confirm the variance signal actually separates rough
from smooth there.

---

## 38. DenoiseLayer + BinaryFilter (Privacy-Zone Camera Mute)

Two more stock Nav2 costmap plugins added to every drive-type's costmap chain
(`nav2_params.yaml`, its `_jazzy`/`_mecanum`/`_mecanum_jazzy`/`_ackermann`/`_mppi`/`_rpp`
siblings, and both `nav2_multirobot_params*.yaml` templates — 9 files, local + global
costmap each), alongside the existing `keepout_filter`/`speed_filter` pair:

- **`denoise_layer`** (`nav2_costmap_2d::DenoiseLayer`) — strips lidar speckle noise
  (isolated lethal cells) from the costmap before inflation, placed right after
  `obstacle_layer` in the `plugins:` list. `minimal_group_size: 2` (default),
  `group_connectivity_type: 8`. Complements `scan_quality_gate.py` rather than
  duplicating it: the gate rejects whole bad scans, this cleans up individual noisy
  returns within scans that pass. Always active, no launch arg — same "safe to always
  list" reasoning as the existing filters.
- **`binary_filter`** (`nav2_costmap_2d::BinaryFilter`) — flips a bool instead of
  KeepoutFilter's no-go or SpeedFilter's grading. Publishes to `<local|global>_costmap/
  privacy_zone_state` (a `std_msgs/Bool`, **not** nested under the node name twice —
  see the bug below), `default_state: False`, `flip_threshold: 50.0`,
  `filter_info_topic: "/gs/binary_filter_info"`.

### Mask + wiring (`gen_privacy_zone_mask.py`, `gs_binary_filter.yaml`)

Same mask-generation shape as `gen_terrain_speed_mask.py` (§36) but binary instead of
graded: a rectangular zone (`--center`, `--size`, optional `--yaw`), mask value 100
inside, 0 outside — matching `gs_binary_filter.yaml`'s `base=0`/`multiplier=1` so
BinaryFilter's `flip_threshold` cleanly separates the two. `gs_binary_filter.yaml` uses
`type: 3` for `costmap_filter_info_server` — Humble's actual
`nav2_costmap_2d::filter_values.hpp` enum is `KEEPOUT_FILTER=0`,
`SPEED_FILTER_PERCENT=1`, `SPEED_FILTER_ABSOLUTE=2`, `BINARY_FILTER=3` (the
`gs_keepout_filter.yaml` comment saying "0 = Keepout/Binary" predates BinaryFilter
getting its own type value — stale, left alone, not touched by this section).

`slam_nav.launch.py gs_privacy_mask:=<path>` starts `gs_binary_filter_mask_server` +
`gs_binary_costmap_filter_info_server` (mirrors `gs_keepout_mask`'s node group exactly,
distinct node names so all three filters can run together) — empty (default) = disabled.

```bash
ros2 run rosnav_bot gen_privacy_zone_mask.py \
    --center 0.0 0.0 --size 4.0 4.0 \
    --out src/rosnav_bot/maps/privacy_zone_house.yaml

ros2 launch rosnav_bot slam_nav.launch.py world_name:=house explore:=true \
    enable_yolo:=true gs_privacy_mask:=src/rosnav_bot/maps/privacy_zone_house.yaml
```

**Mask coordinates are map-frame, not Gazebo-world-frame, under live SLAM:** a fresh
`slam_toolbox` session's `map` frame starts at wherever the robot spawned, not at
Gazebo's world origin (confirmed while testing this — a mask centered on
`multi_terrain_robot_diff`'s actual spawn point, (-9.2, 0.0) in world coordinates, landed
0 cells under the robot because the live SLAM map frame was still near (0, 0) at that
point in the run). `--align-to` an existing *saved* map (§36's convention) works because
`map_saver_cli` bakes in that session's map-frame origin, which a fresh SLAM run in the
same world approximately reproduces from the same spawn point. For a fresh live-SLAM
test with no saved map yet, center the zone near (0, 0) instead of the world-frame spawn
coordinate.

### `yolo_detector.py` — privacy-zone mute

New `privacy_zone_topic` parameter (default `local_costmap/privacy_zone_state`,
namespace-prefixed like every other topic param) subscribed as `std_msgs/Bool`;
`_infer_tick()` returns immediately while it reads `True` — no inference, no detections
published, no annotated image — logging the transition once on each edge
("Entering privacy zone — muting YOLO inference" / "Leaving … — resuming …"), not every
tick. This is the one BinaryFilter zone actually gets consumed by something — the
tradeoff flagged when this was proposed (a filter mask alone is inert without a
consumer) is addressed here rather than left as a stub.

**Real bug hit and fixed while building this:** `yolo_detector.py`'s privacy-zone
subscription was first wired to `local_costmap/local_costmap/privacy_zone_state` — a
reasonable-looking guess by analogy with the `[local_costmap.local_costmap]` node-name
prefix seen in nav2's own log lines, but wrong. `BinaryFilter`'s `binary_state_topic`
param is *relative to the costmap node's namespace* (`/local_costmap`), not its fully-
qualified node name (`/local_costmap/local_costmap`), so the real topic is
`/local_costmap/privacy_zone_state` (confirmed live via `ros2 topic list` /
`ros2 topic info` — the doubled-up path returned "Unknown topic"). With the wrong topic,
BinaryFilter's logged `Switched on`/`Switched off` transitions were real (confirmed in
the costmap's own log) but `yolo_detector.py` never saw them — no error, no warning, just
silent no-op muting. Fixed by dropping the duplicated `local_costmap/` segment; re-verified
headless with the robot actually crossing the zone boundary under live `explore_lite`
exploration: `yolo_detector` logged "Entering privacy zone — muting YOLO inference" the
moment `BinaryFilter` switched on, and zero further detection log lines followed until
teardown.

**Verified (2026-09-13):** headless launch (`multi_terrain_robot_diff`, `explore:=true`,
`enable_yolo:=true`, isolated `ROS_DOMAIN_ID`) showed `denoise_layer` load cleanly on
both costmaps ("Using plugin"/"Initialized plugin", no errors), `BinaryFilter` toggling
`Switched on`/`Switched off` live as the robot moved in and out of a 4x4m test zone
centered near the SLAM map origin, and `yolo_detector.py` muting inference exactly on the
"Switched on" edge with no detections logged afterward. Clean teardown, no lingering
process on that domain.

## 39. Exploration stalls: what actually caused them (2026-10-12)

A long mapping session chased "robot stops, map stops growing" across DWB, RPP and MPPI. Most of it was
**not** the controllers. Causes found, in the order they cost time:

| # | Symptom | Real cause | Fix |
|---|---|---|---|
| 1 | Map frozen at exactly ~1,100 cells; `map->odom` goes stale; explorer idle | `scan_quality_gate` dropped every scan with >50% NaN beams. A robot facing a long corridor or an open spawn sees that many out-of-range beams, so SLAM got no input | `max_nan_ratio: 0.97` in `_common.scan_quality_gate_node` |
| 2 | Thousands of `Transform data too old (map to odom)`, flaky runs | ~4,300 stale Fast DDS shared-memory files in `/dev/shm` left by `kill -9` of ROS/Gazebo processes. Cleaning cut TF errors ~36x in one A/B | `scripts/clean_fastdds_shm.sh` (dry run by default; only your own, unused, >5 min old files); stop sims with SIGINT, not `kill -9` |
| 3 | Robot crawls near walls | `collision_monitor` SLOWDOWN zone (1.0 m) scaled every command to 40% in corridors | `slowdown_distance` 1.0 -> 0.6 |
| 4 | MPPI "never moves" | `visualize: true` + `batch_size: 2000` starved the controller loop; rectangle footprint is larger than the old octagon | `visualize: false`, `batch_size: 1000` |
| 5 | Controller TF view frozen while TF is healthy on the wire | Not solved. `controller_server` keeps `map->odom` at one stamp while `/tf` carries fresh data. Hunter run: no tf2 warnings, threads idle. The slam_toolbox pose-graph autosave (`posegraph_autosave`) looks like a trigger: runs with it on froze, runs with it off did not (small sample) | `posegraph_autosave` is now **off** by default |

### Controller TF freeze: 2026-10-31 findings
Still unsolved, but narrowed down (slam_toolbox + RGB-D unless noted):
- **Load decides when it hits.** No camera: no freeze in 14 goals. Camera on: full-res 1280x960 ~40 s sim time, 424x240 ~220 s, +split bridge ~340 s. Defaults are now 640x480, RGB-D 10 Hz, depth cloud off the costmaps and bridge (`/camera/depth/points` was ~1.2 M points/frame). That alone did not remove it (froze at ~97 s on a loaded machine).
- **`tf_relay:=true`** (experimental, `scripts/tf_relay.py`): Nav2 listens to `/tf_nav` + `/tf_static_nav` fed by one local relay. Froze at ~283 s instead of ~97 s with 59% of the cafe explored. At the freeze `map->odom` is still live on `/tf` and `/tf_nav` (~10 Hz, fresh stamps) and the relay keeps forwarding, while controller_server's buffer sits at 283.5 s and its executor keeps running. So DDS reception is not the cause; the TF buffer/listener inside controller_server stops absorbing data. `drop_regex` can drop wheel/joint frames; it logs per-frame counts to tune it.
- **2026-11-01 night runs (load 10-20, own `GZ_PARTITION`):** (1) plain DWB, slam_toolbox, **no camera, no MPC node** froze at 35 s sim time with 1 goal — so neither camera load nor the MPC node is required to trigger it, and the older "no camera = clean" result does not hold. (2) `controller:=mpc` (controller_server only does goal checking) reached **7 of 8 frontier goals genuinely** (51.6% of the cafe) before freezing at 122 s; the freeze is *always first seen on the first `Passing new path to controller` after a goal begins*. (3) `tf_relay:=true tf_relay_restamp:=true` (map->odom republished at 20 Hz with fresh, monotonic stamps) froze at **9.2 s**: even a perfectly regular stream is not absorbed, so it is not the stamps or the publisher. (4) planner_server's TF listener (separate process, same `/tf_nav`) kept working while controller_server's did not -> the problem is specific to the controller_server process. Cyclone DDS and a Humble Fast-DDS regression report (nav2 #3014/#3018) were already excluded. A per-node lifecycle restart is not safe: the lifecycle manager's 4 s bond would take the whole stack down.
- **Local-costmap layer test (2026-11-01):** swapping the local costmap's `VoxelLayer` for `ObstacleLayer` (scan only) moved plain-DWB's freeze from 35 s to 262 s (10 goals accepted, 6 reached, 56.4% explored) but did not remove it. Every mitigation so far (less camera data, relay, lighter costmap) only delays it, which points at something inside controller_server accumulating or starving over time, not at a single bad input. `VoxelLayer` was left in place (needed for `lidar_type:=3d`).
- **ROOT CAUSE LOCATED + FIXED (2026-11-01):** bisecting the local costmap: with *no* obstacle layer there was no freeze in 548 s; with `ObstacleLayer` on `scan` (no denoise) it froze at ~223 s; with `VoxelLayer` + `scan`+`points` at 35-122 s. The trigger is the local costmap's **LaserScan observation source**, which creates a tf2 `MessageFilter` on controller_server's TF buffer (waiting for `laser_frame->odom` at every scan stamp); after a while that buffer stops absorbing `/tf` ("Transform data too old"). Fix: `scripts/scan_to_odom_cloud.py` republishes `/scan` as a PointCloud2 **already in the odom frame**, and `_common.use_odom_scan_cloud()` repoints the local costmap's obstacle layer at it (`sensor_frame: base_link` for the raytrace origin) — nothing left to wait for. Verified in the cafe, plain DWB: 850 s and 16 goals, no freeze (before: 35/223/262 s); with the RGB-D camera on: 452 s, no freeze (before: 40-97 s). Now the default (`local_scan_cloud:=true` in `slam_nav.launch.py`). Open: frontier goals show more 'no progress for 20 s' timeouts (5 reached of 16) — unknown whether that is the cloud source (no inf-range clearing) or normal; compare against a frozen-free baseline. `multi_robot.launch.py` now has `local_scan_cloud:=true` and, from 2026-11-18, fleet-wide `global_scan:=false` (drops each robot's global-costmap `scan` source after namespacing via `_common.global_drop_scan_patch`; a 730 s 2-robot cafe headless run (2026-11-18) showed no pose freeze with an active goal: robot goals ok/fail 22/0 and 16/2, 0 'zero length', 2 'Failed to make progress'; frontier exploration completed at ~250 s (47.5k cells), after which 16 manually sent goals all succeeded, so minutes 4-12 were exercised only by those. The actual tf2/MessageFilter defect is not diagnosed.
- **Disproved:** hold/relay keepalives from the ORB bridge, future-dated sidecar stamps, controller type/rate, `transform_tolerance`, depth points in costmaps, Fast DDS vs Cyclone, SLAM backend (RTAB-Map, ORB-SLAM3, slam_toolbox, AMCL all freeze).
- **Oddity:** slam_toolbox `map->odom` jumps ~0.51 m about every 10 s in the cafe, each triggering `costmap_ghost_clear`.
- **Measurement caveat:** the dev machine is shared; ~17 `gz sim` jobs from another project push load to 70-90, which stops this sim from even starting its clock. Earlier timings were taken under unknown load and may be inflated or shifted. Use a distinct `GZ_PARTITION` and check `uptime` before trusting a freeze time.
- **ORB-SLAM3 sidecar needs `LD_LIBRARY_PATH=$HOME/.local/lib`** (libpango_windowing.so) when started by hand, or it exits 127 and `map` never appears.

### Watchdogs
- `slam_stall_watchdog.py` (on by default, `slam_watchdog:=true`): if `map->odom` is stale while `/scan` still
  arrives, SIGKILLs slam_toolbox (exact child PID only) and the launch `respawn=True` restarts it; with an
  autosaved pose graph it reloads it at the odom-propagated pose. If `/scan` is silent it does nothing
  (that was the scan-gate bug, a restart cannot help). `multi_robot.launch.py` runs the same watchdog for the SLAM
  robot (`slam_watchdog:=true`, frames/topic passed as parameters, `process_also_match` so only that robot's SLAM is
  killed) and starts slam_toolbox as a direct `respawn=True` node instead of the stock include.
- `tf_freeze_watchdog.py` is **experimental and off** (`tf_watchdog:=false`): the controller's error is logged by a
  non-node logger and never reaches `/rosout`, and a manual Nav2 lifecycle RESET deadlocked in costmap cleanup.

### Judging a map
Cell count lies. `compare_gt` style checks against a reference built from the simulator pose + the same scans
give wall error and the share of walls within 10 cm; `bbox_fill` (known cells / bounding box of the known area)
shows an unfinished map (house with RPP: 47%, even though it had only 6 frontier clusters). A run that ends on
"map unchanged for N s" is stalled, not finished.

### Update 2026-10-13: the controller TF freeze appears when sims run concurrently
- Hospital, RPP + `frontier`, three sims started together after a reboot: **6 of 6 froze** within 46–306 s (with or without
  the benchmark probe attached, so the probe is not the cause). One sim alone: 0 TF errors in 15 min.
  Real-time factor stays 1.00 even with three idle sims and CPU load ~10/22, power profile balanced on AC, code unchanged
  since the clean runs. The exact mechanism is not found. **Benchmarks must run one sim at a time**; every house run in
  this session was done three at once, so the "the house always floods" conclusion is unreliable until redone alone.
- The freeze signature is the same in every case: the controller's latest `map->odom` stays at one stamp while `/tf` is
  fresh on the wire and its own local costmap (`odom->base_link`) has no TF errors, i.e. one reader stops receiving one
  writer's samples. No tf2 warning appears.
- RTAB-Map (`slam_algo:=vslam`): give every run its own `rtabmap_db:=` (runs sharing `~/.ros/rtabmap.db` abort), keep
  `map_always_update: True` (otherwise a stationary robot never gets map updates and the explorer sends no goals), and
  use `vslam_variant:=C` (lidar grid; the default depth-camera grid is a small blob whose frontiers are trivial goals).
  Variant C maps well (5.2 cm wall error on the maze) but showed the freeze at the first goal when run beside other sims.
- Static checks worth repeating: every script CMake installs must be executable in the source (`--symlink-install` links
  to the source file); fixed for `bt_server.py`, `pid_controller.py`, `train_frontier_ppo.py`.
- A laptop that suspends while idle kills unattended runs (seen 2026-10-13 01:02). Wrap long queues in
  `systemd-inhibit --what=sleep:idle:handle-lid-switch ...`, and keep working files out of `/tmp` (cleared on reboot).

**Correction (same day):** the freeze is not only a concurrent-sims effect: 19 of 27 single-sim logs have it (hospital 13,256 errors,
multi_terrain 4,909, RTAB-Map C 181-354 on every world). RTAB-Map "not driving" is this freeze: its map matches the walls (3-6 cm) but the
robot never leaves, and Nav2 reports "Reached the goal!" while its TF check fails. The scheduler reruns jobs with >500 such errors.
First transport test (hospital): `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` gave 0 errors over 1,220 s (Fast DDS: 13,256). One run, not proof.

### Controller notes (same explorer, hospital)
All three produce accurate maps when they run (RPP 3.6-4.1 cm, MPPI 2.4 cm). MPPI is slower; DWB left the start
in none of the house runs. Best default for exploration so far: RPP + `frontier`; MPPI + `builtin` is the
accurate-but-slow alternative.

**TF freeze fix (2026-10-15):** slam_toolbox `transform_publish_period` 0.02 -> 0.1 in `mapper_params_online_async.yaml`. Same house world, one sim alone: 0.02 gave 9081 "Transform data too old" errors and the robot never left the start; 0.1 gave 0 errors and the robot explored. Inert costmap filter plugins are now also stripped in `multi_robot.launch.py`.

## 40. Overnight benchmark results (2026-10-13/14)

One headless run per cell, one sim at a time; full tables, thumbnails and charts in `local/overnight/REPORT.md` (gitignored).
Wall error is measured against the ground-truth-pose reference; a run with more than 500 controller TF errors is "frozen" (§39) and not representative.

| Question | Result |
|---|---|
| Best 2D SLAM | slam_toolbox and Cartographer are close: simple_rooms 98-99k cells, 3.3-3.7 cm; hospital 113-128k cells, 4.3-4.6 cm |
| Visual / visual+lidar SLAM | RTAB-Map C maps accurately (3-6 cm) but never drove (0.0 m, the TF freeze); visual+lidar is 26-58 cm off |
| 3D lidar | hospital slam_toolbox 96k cells but 21.7 cm; RTAB-Map 3D 34-50 cm and not driving. Wide 3D (30 deg, 0.4 m mount) needed a scan-band fix (see bugs below) |
| Explorers | `builtin` best: simple_rooms 84.9k cells / 3.0 cm, hospital 57.9k / 2.7 cm; `explore_lite` fails on hospital (1.1k cells) |
| Controllers | RPP is the only one that finished cleanly; DWB and MPPI froze or stalled in 3 of 4 runs |
| Worlds mapped | cafe, coverage_100, aws_warehouse, small bench room map; office, empty_room, cluttered bench room gave 0 cells; maze, warehouse, depot, tugbot froze |
| Multi-terrain drive types | mecanum travelled 51 m (319k cells, 90 cm error), diff 9 m (79k, 46 cm), ackermann 0 m |
| TF-freeze tests | Cyclone DDS, Fast DDS without shared memory, split bridge, slower TF, 640x480 camera: none fixed RTAB-Map; single clean hospital runs on these settings proved nothing, the freeze is intermittent |

Bugs found by these runs: multi_terrain spawn faced the ramp (collision stop) and the start point lay outside the SLAM map (no frontiers) - fixed with a new spawn and marker pillars; the 3D lidar scan band was relative to the sensor, so a taller mount projected an all-NaN scan - the band now follows the mount height; benchmark runs overwrote the ready-made maps in `src/rosnav_bot/maps/` - runs now save to `local/work/automaps/`.

## 41. RTAB-Map cafe map from the `.db` (2026-10-14)

`slam_algo:=vslam` run on cafe → `~/.ros/rtabmap_cafe.db` (231 nodes, 20 loop-closure links). The 2D map needs no live run: the db's `Admin.opt_map` is a zlib'd int8 grid (386×211, origin `opt_map_x_min/y_min`, res `opt_map_resolution`; `<0` unknown, `>=50` occupied) → `maps/map_cafe_rtab.*`. It covers only the 86 nodes in working memory at shutdown. Versus slam_toolbox `map_cafe`: 111 vs 59 m² free, more speckle (248 vs 77 isolated ≤3-cell blobs); wall accuracy vs ground truth not yet measured. Coloured cloud: `rtabmap-export --cloud --voxel 0.02 --max_range 6 --output cafe cafe.db` (682k points).

**`vslam_variant:=H` (2026-10-14, now the default).** The depth-camera grid of variant A (normals segmentation, 8 m range, no denoise) leaves streaks of floor-grazing obstacle points. Headless benchmark, `scripts/benchmark_vslam_variants.sh`:

| world | variant | free m² | isolated specks | pose RMSE |
|---|---|---|---|---|
| cafe | A | 107 | 178 | 0.18 m |
| cafe | F (range 4) | 56 | 33 | 0.024 m |
| cafe | H | 104 | 2 | 0.019 m |
| maze | A | 117 | 365 | 0.007 m |
| maze | H | 80 | 1 | 0.015 m |

H = F (height filter, no normals segmentation) with `Grid/RangeMax` 6, `NoiseFilteringMinNeighbors` 3, `MinClusterSize` 10. C (lidar grid) leaks through the cafe's glass windows (467 m² free, 3.8 m RMSE). Caveat: single runs; Nav2 goals were 0 on maze (TF freeze, §39), so maze coverage is not a fair comparison.

## 42. Outdoor terrain navigation (2026-10-16)

`outdoor.world` is a Fuel heightmap bowl (gentle, max ~6.8 deg), driven with `lidar_type:=3d slam_algo:=3d`. What had to change for the robot to move at all:

- **Slope layer** (`scripts/terrain_traversability.py`): a 2D obstacle layer marks anything above `min_obstacle_height`, so on a slope the ground itself became lethal (rings of ground hits). The node levels `/points` with the IMU roll/pitch, bins it into a 0.25 m height grid and marks a cell blocked if the neighbour slope is > 25 deg or the in-cell height spread is > 0.25 m (the uphill cell is the wall). It publishes `/points_traversability` in `base_link`: blocked points at z 0.3 (marked), ground points flattened to z 0 (raytrace clearing only). The costmap `points` source reads that topic. Untested on a steep slope.
- **Wheels**: cylinder wheel collisions against the heightmap gave almost no traction (diff and mecanum); `robot_core.xacro` now uses sphere collisions. Even then the drive stalls below ~0.08 m/s / 0.3 rad/s, so DWB has `min_speed_xy: 0.08`, `min_speed_theta: 0.3`.
- **Scan gate**: the 2D scan is a thin slice of the 3D cloud and is legitimately ~100% NaN in open ground; `scan_quality_gate` rejected it, `/scan` went stale and `collision_monitor` latched STOP (`sensor_dead`). The gate is now disabled for `lidar_type:=3d` (3D SLAM uses `/points`).
- **Maps**: an open bowl has nothing to map (~99.7% free); RTAB `/cloud_map` came out flat (z = 0) and the RTAB grid marks slope ground as obstacles. Details and open items: `docs/TODO.md`, "Outdoor navigation session".
- The controller TF freeze (§39) still appears here when another sim shares the machine; run one sim at a time.
- **Localization accuracy bench** (`scripts/localization_accuracy_bench.py` + `scripts/scripted_drive.py`, outdoor_rocks, one sim, no explorer):
  true pose from gz `/model/<m>/odometry_with_covariance` bridged to `/gt_odom`; each estimator is rigidly aligned to it at the first
  sample, then position error is sampled at 2 Hz. A scripted open-loop square (4 m sides) drives the robot. Two runs, same loop:

  | estimator | run 1 RMSE (4.4 m travelled) | run 2 RMSE (10.6 m travelled) |
  |---|---|---|
  | wheel odometry | 1.43 m | 0.38 m |
  | EKF (`/odometry/filtered`) | 0.69 m | 0.14 m |
  | RTAB-Map `map->base_link` | 0.69 m | 0.14 m |
  | GPS-fused EKF (`/odometry/global`, ROSNAV_GPS=1, sim GPS 0.5 m noise) | n/a | 1.02 m |

  Caveats: only two runs and the distance driven differs a lot between them (wheel slip on the heightmap), position error only (no yaw),
  and the GPS EKF was still converging at the alignment sample, which inflates its number. What it does show: the EKF beats raw wheel
  odometry by 2-3x, RTAB adds no correction on this short loop (it equals the EKF), and the GPS stack runs end to end (`/gps/fix` ->
  navsat_transform -> `/odometry/gps` -> map-frame EKF; run it with `publish_tf:=false` next to RTAB so the two `map->odom` don't fight).

- **Outdoor rerun (2026-12-13, load-contended machine, one 5.7 m open-loop square on `outdoor_rocks`):** RMSE wheel odom 1.25 m, EKF 1.02 m, RTAB-Map 0.76 m, GPS EKF 1.56 m (GPS number is still not trustworthy: yaw 20 deg off, `publish_tf:=false`, 0.5 m sim noise). RTAB now beats the EKF here, with the terrain profile below. One run only.
- **Terrain profile (untested on a slope):** on `outdoor*` / `multi_terrain` the RTAB-Map node uses `Grid/NormalsSegmentation=true`, `Grid/MaxGroundAngle=35`, `Grid/NormalK=30`, `Reg/Force3DoF=false` instead of the 0.08 m height cut (which made slopes walls). Indoor worlds unchanged.
- **Nav2 aborts: cause NOT established (corrected 2026-12-13).** The first `outdoor_rocks` run aborted goals ("no plan points in the free local costmap") at machine load ~40; matching local/global inflation (both 0.40 m, `nav2_params.yaml`) was followed by successes, but that was not an isolated test. A proper A/B on `rough_terrain` (8 seeded random goals each, clean domain, one run each) found no benefit: new settings (inflation 0.40/0.40, smoother accel 0.8/1.5) reached 4/8 (3 planner rejections at the live-map edge, 1 stuck), old settings (0.35/0.55, smoother 3.0/3.5) reached 5/8 (1 abort, 2 timeouts, one of them stuck). That difference is within noise (the goal sequences diverge because the robot is not reset). Both configs show the same failure: a goal accepted but the robot moves ~0.2 m in 80 s (about 1 in 8). So the inflation/smoother edits are neutral on this evidence and the aborts were more likely load/timing or the denser `outdoor_rocks` world. Raw numbers: new 4/8, median 70 s, efficiency 1.01; old 5/8, median 57 s, efficiency 0.98. `terrain_traversability` was not the cause (offline, 0-0.5% false blocks on 0-10 deg ground, `test/test_terrain_ring_ground.py`).
- **Smoother navigation (2026-12-13):** `velocity_smoother` allowed 3.0 / 3.5 (m/s^2, rad/s^2), i.e. no smoothing at all; now accel 0.8 / 1.5, decel -1.5 / -2.0 in `nav2_params.yaml` (starts are gentle, stops stay firmer; `collision_monitor` still brakes on its own). Applies to every world using that file. Not compared quantitatively against the old values.
- **`rough_terrain` run (2026-12-13, rolling hills + rocks + trees, 3D lidar, RTAB terrain profile):** goal (3, 0) SUCCEEDED (ended 2.76, -0.05); goal (5, 3) reached (4.35, 2.49) when my 110 s timeout expired (slow sim, not an abort). `terrain_traversability` blocked ~0-1% (hills are gentle). Map saved as `maps/map_rough_terrain.{pgm,yaml,png}` (mostly free with unknown shadows behind rocks, as expected for a sparse lidar). Two goals, one run.
- **`multi_terrain` run (2026-12-13, 12 deg + 22 deg ramps, staircase, rough patch; machine load 30-35):** the terrain layer behaves as designed: the 22 deg ramp and the stair block show up as blocked cells (24-26% of points) with inflation, and the plan goes around them. Goal (5, 2) beside the 22 deg ramp was reached by the end of the run (ended 4.9, 1.9). Goal (5.5, -2) at the 12 deg ramp produced no result in my 100 s window and the robot stayed near the start for it, so **no ramp was climbed** and this run says nothing about whether the base can climb them (`docs/TODO.md` already notes risers above ~7 cm are too high for it). Map saved as `maps/map_multi_terrain.{pgm,yaml,png}`. Media: `images/multi_terrain_nav_viz.mp4`, `images/multi_terrain/chase.mp4` (follow camera only), `images/multi_terrain_map_path.png`.
- **Goal benchmark (`scripts/nav_goal_bench.py`):** N seeded random goals on clear free cells of `/map` (2.5-5.5 m away, 0.8 m clearance, not near the map edge), robot not reset between goals. Per goal: SUCCEEDED / ABORTED / TIMEOUT, sim time, straight-line vs driven distance, path efficiency, final error; a goal only counts if Nav2 succeeded AND the robot ended within 0.5 m. `ROSNAV_NAV2_PARAMS=/abs/path.yaml` makes `slam_nav.launch.py` use another Nav2 params file, for A/B runs. Unit-tested goal picking: `test/test_nav_goal_bench.py`.
- **`rough_terrain` slope statistics (offline, from the heightmap):** median 5.2 deg, p90 11.1, p99 19.9, max 26.7; 13% of cells > 10 deg, 0.01% > 25 deg. Real relief, but almost nothing reaches the 25 deg blocked threshold, so this world barely exercises the slope layer. A steeper world is still needed.
- **Benchmark pitfall:** a leftover sim from an earlier run on the same `ROS_DOMAIN_ID` made a benchmark abort every goal instantly. Give each benchmark its own domain and stop it by checking the process environment, not by a guessed process group.
- **Map accuracy tool (`scripts/map_accuracy_eval.py`, offline):** rasterises the world's collision boxes/cylinders/spheres into a ground-truth grid and scores a saved map against it over known cells only (precision, recall, IoU, a 2-cell-tolerance precision, unknown fraction). Flags `--ignore-tilted` (skip ramps) and `--min-top` (only count tall obstacles). Nav2 writes unknown as grey 205, which the yaml thresholds would read as free; the tool undoes that. On `map_multi_terrain` (a short ~5 m drive, 39% unknown): 10 real vertical obstacles, precision 21%, recall 17% (tolerance precision 32%). Meaningless as a mapping-quality score because the map barely explored; the tool is ready for an explore-mode map. Heightmap worlds are unsupported. Tests: `test/test_map_accuracy_eval.py`.
- **Ramp traction (config check, not a sim result):** world surfaces and drive wheels use friction mu = 1.0, so the simple rule mu >= tan(slope) allows ~45 deg; traction is not what limits this base on the 12/22 deg ramps. Motor torque, the 0.5 kg chassis + sphere wheel collisions and DWB's 0.15 m/s cap are not checked. A real ramp climb run is still open.
- **Graded terrain cost (research, UNVERIFIED, web fetch failed so only search summaries were read):** the no-C++ route is to publish a graded `nav_msgs/OccupancyGrid` (0-99) and load it as a second `nav2_costmap_2d::StaticLayer` with `trinary_costmap: false`; open questions are whether a static layer re-aligns in a rolling window and how unknown cells merge. Candidate mapping: `risk = max(slope/s_max, spread/r_max)`, `cost = 99 * clip((risk-0.3)/0.7, 0, 1)^2`, with s_max calibrated in sim, not guessed. Nav2's Ground Consistency layer needs Jazzy; vox_nav replaces the planner; neither fits Humble cheaply. Not implemented.
- **Why goals stall (diagnosis, 2026-12-13, `rough_terrain`, DWB, 8 goals, two runs of identical settings: 1/8 and 1/8):** a 2 Hz sampler on `/cmd_vel_nav`, `/cmd_vel_smoothed`, `/cmd_vel`, `/odom` showed DWB commanded rotate-only 64-70% of the time, in stretches of 30-64 s that start right when each goal is accepted, with 369 left/right direction flips in 803 rotate samples (it hunts, net rotation ~0) and the local costmap around the robot was clear. A direct turn test (publish `/cmd_vel`, compare Gazebo true yaw with wheel odom) showed the base turns exactly as commanded (true and odom yaw rates agree in every row; apparent sign flips at >=0.5 rad/s were my 7 s measurement window wrapping past pi), so this is NOT traction or deadband. Run-to-run variance is large (identical settings gave 4/8 earlier, then 1/8 twice, with a different goal set), so any 8-goal comparison is weak.
- **Regulated Pure Pursuit (`controller:=rpp`), same benchmark:** 2/8 (5 aborted, 1 timeout), only 2 direction flips (no dithering) but still 46% rotate-only (deliberate rotate-to-heading) and two aborts ended within 0.25 m of the goal. Not clearly better than DWB at this sample size.
- **Progress checker change (`PoseProgressChecker`, `required_movement_angle: 0.5`):** an in-place turn now counts as progress. `rough_terrain`, 8 seeded goals, DWB, one run per setting: old `SimpleProgressChecker` 1/8 (twice), new 7/8 (88%, median 47 s, path efficiency 0.94). Rotate-only time fell 64% -> 38%. Single run each, one world, n=8: a strong signal, not a statistic. The repeat with more seeds is open (`todo.md`).
- **Terrain navigation visualiser:** `scripts/nav_terrain_viz.py` renders (headless, matplotlib, sim-time paced) the global map + trail + plan on the left and the local costmap + terrain-blocked points on the right (ground points show the hill contour rings), plus `map.png`.
- **Recorder sync fix:** `headless_multicam_record.py` now writes frames on a constant sim-time grid from the image header stamps (repeats fill gaps), so cameras stay in sync under load; earlier recordings had 67 to 1900 frames per camera. `images/rough_terrain/{chase,top,orbit,side}.mp4` each have ~1265 frames (one file per camera, no composite).
- **Headless multi-camera recording:** `scripts/headless_multicam_record.py` spawns chase / top / orbit / side cameras in a running headless sim, moves them with `/world/<w>/set_pose` from the robot's real pose (`gz topic -e .../pose/info`; odometry z is 0 on a heightmap), and writes 1920x1080 h264, one separate file per camera (`--composite` adds a 2x2 tile). Image frames go through the ROS bridge because the gz python protobuf clashes with system protobuf.

### Optional ros2_pulse for fleet health (2026-11-03)
`multi_robot.launch.py pulse:=true` preloads `libros2_pulse.so` (apt `ros-humble-ros2-pulse`, by TanayK07) into every launched process with `ROS_TOPIC_STATS_FORMAT=jsonl`; it writes one log per process. `fleet_health.py` then takes each robot's odom/scan rate from those logs (`scripts/pulse_rates.py`, newest full window, largest of pub/recv, logs older than 15 s ignored) instead of subscribing to every `/<ns>/odom` and `/<ns>/scan`. A robot pulse has not reported keeps the old subscriptions, and not installed = a launch warning only, so nothing breaks and nobody has to install it. `/fleet/health` gains a per-robot `source` (`pulse` | `subscription`). Pulse rates are 5 s window averages, so they react slower than the 2 s subscription window. Verified live in the cafe: 2 robots with and without pulse, and 4 robots with pulse (all `source: pulse`, ~47 Hz odom, ~9.3 Hz scan, no node died; `ros2 topic hz` agreed: scan 10.0, odom 50.0). The `/diagnostics` bridge (`pulse_bridge`) is not used here.

### Fleet explore fixes (2026-11-03)
- `frontier_coordinator.py` ignores a Nav2 SUCCEEDED when the robot barely moved (or it came in under 0.5 s): the frontier is not marked visited and that robot's goals are held with a backoff up to 30 s. Before, goals "reached" 0.1 s after acceptance swallowed all 27 frontiers in ~10 s.
- `fleet_health.py` adds `progress: stalled` (overall WARN) when `/exploration/stats` shows no change for `stall_s` (60 s) while frontiers remain.
- `multi_robot.launch.py explore_localization:=static` (default) gives non-SLAM robots a fixed `map->robotN/odom` at their spawn pose instead of AMCL. AMCL re-initialises on every republished SLAM `/map`, so a stationary robot published no `map->odom` and its controller failed with "Transform data too old". `explore_localization:=amcl` restores the old behaviour. Sim only: it assumes each robot's odom origin is its spawn pose.
- Still open: robot1 (SLAM) controller_server `map->odom` freeze, see todo.md.

### nav2_bringup_watchdog and rosnav_doctor (2026-11-03)
- `scripts/nav2_bringup_watchdog.py` (always launched by `multi_robot.launch.py`, 20 s in): under load a Nav2 lifecycle manager can abort bringup (`get_state ... async_send_request failed`) and that robot then rejects every goal. The watchdog polls `/<robot>/lifecycle_manager_navigation/is_active` and, after a 45 s grace, calls `manage_nodes` RESET then STARTUP (max 4 retries). In a 4-robot prebuilt-map run it reported all four robots active.
- 2026-11-08: single-robot `slam_nav.launch.py` now starts the same watchdog at t=20 s (`robots: ['']` = no namespace, `restart_manager: false` because that launch does not respawn the manager). Before this, a headless maze run lost Nav2 to `planner_server/get_state ... (timeout)` and stayed inactive forever; running the patched watchdog on that stuck sim brought all Nav2 servers active and the explorer started sending goals.
- `scripts/rosnav_doctor.py` (`ros2 run rosnav_bot rosnav_doctor.py [--robots a,b] [--sample 5] [--json]`): per-robot `map->odom` / `odom->base_link` age, Nav2 active, odom and scan Hz, `/map` growth, then a named likely cause. Diagnosis is the pure function `diagnose()` (7 unit tests). Exit 0/1/2 = OK/WARN/ERROR.
- Caveat: with the shared machine at load 90+ the fleet tests are not reliable (aborts, fake successes, ~half-speed sim); retest on a quiet machine.

### Offline merge accuracy (2026-11-03)
`map_merge_known.py` now has pure `project_grid` / `merge_grids` (same output as before, covered by `test/test_map_merge_known.py` on the real cafe map: overlap reproduces the world, a rotated + shifted robot frame is undone by its pose, OCCUPIED > FREE > UNKNOWN, bounding box + margin, empty/absurd input). `scripts/merge_accuracy_offline.py [map.yaml]` splits a saved map into two robots (20% overlap), perturbs robot B's pose and scores the merge with the `map_accuracy.py` metrics. Cafe: F1 1.00 at 0.1 m, 0.99 at 0.2 m, 0.93 at 0.4 m position error; 0.99 / 0.99 / 0.95 at 1 / 2 / 5 deg yaw error. Small overlap, so optimistic for dense overlap. Also tested without a graph: the coordinator spurious-success guard (`test_frontier_coordinator_spurious.py`) and the `/fleet/health` stall rule (`progress_stalled`).
- Accuracy tests on the real cafe map (no sim): `test_collab_loop_closure.py` - the C-SLAM matcher recovers translation error within one 0.1 m step and yaw within one 0.02 rad step, and fails as expected outside its 0.5 m window; `test_frontier_detection_accuracy.py` - on a partly explored map every coordinator frontier is near a real free/unknown boundary with its goal on a known-free cell, every boundary cluster of 0.5 m or more is detected (recall), and a fully explored map yields none.

- **`terrain_traversability` slope fix (2026-12-13):** the slope between neighbouring cells used the *cell spacing* (0.25 m) as the denominator, but with a sparse 3D lidar the lowest points of neighbouring cells are often >1 m apart, so a 10 deg ramp read as ~35 deg and was blocked (the planner then routed round the hill). It now divides by the true horizontal distance between those points, never less than the cell spacing (so it can only relax the old rule). Tests: `test_terrain_ring_ground.py`.
- **`ramp_park` world (`scripts/gen_ramp_world.py`):** three drive-over hills (up-ramp, plateau, down-ramp, one extruded polyline each, smooth S-profile, 10/15/20 deg peak grade, down side 1.5x longer), walls and pillar rows. A knife-edge foot stopped the robot at the base (low chassis); the eased foot fixed that. Verified with the *true Gazebo pose* (`gt_waypoint_drive.py`, no SLAM): the robot climbs the 10 deg hill to the plateau (z = 0.775 m = 0.70 hill + 0.075 reference height). **Not solved:** (a) it stalls on the steepest part of the 10 deg climb at 0.15, 0.25 and 0.4 m/s alike (1 kg robot, mu 1.0, so not torque; cause not found), taking 25-50 s to get through; (b) afterwards it wanders to the lane edge and stops; (c) at 0.25 m/s it fishtails on a steeper down-ramp (free-rolling front wheels, mu 1e-6). The 15 and 20 deg hills have not been climbed. Clips: `images/ramp_park/climb_chase.mp4`, `climb_iso.mp4`, `images/ramp_park_climb_chase.gif` (2x speed).
- **SLAM pose is not trustworthy on the hills (important):** in closed-loop Nav2 runs on `ramp_park` the map->base_link z rose to 0.2-1.2 m and x ran to 20 m while Gazebo truth said the robot was still at the foot (z 0.077, x 0.09). Long uniform hills + distant walls give the lidar matcher nothing along x, and wheel slip on the stall feeds odometry. Always log the Gazebo truth next to the SLAM z before calling anything a climb. The earlier "z tracks height" reading in these runs was drift.
- **Load check:** before any benchmark, list leftover nodes per `ROS_DOMAIN_ID`. 21 orphans of mine from earlier runs on domains 94-96 made the robot crawl (0.01 m/s for a 0.3 m/s command) until they were stopped; after that the same test drove at normal speed.
- **New tools:** `lidar3d_live_viz.py` (live 3D view: height-coloured map, live scan, pose and trail, fixed camera), `nav_waypoints.py` (waits for map + TF, retries a lost goal reply), `gt_waypoint_drive.py` (true-pose waypoint driver for physical-capability tests), `cloud_map_builder.py` (now saves on INT/TERM).


### 42.x Terrain risk, 3D local view, planner options (2026-12-13)

- `terrain_traversability.py` now also publishes `/points_traversability_risk` (z = graded risk 0..1, 1.0 = at the slope/step blocking limit). The blocking cloud `/points_traversability` is unchanged and still binary (z = `mark_z` or 0), so it is not a height.
- `nav_terrain_viz.py`: right panel colours terrain by that risk with a labelled colourbar; `-p local3d:=true` draws it as a 3D view (`local_range` m half-width, traversability node `max_range` is 6 m) with the global plan overlaid in green. Offline 3D smoke test on synthetic points only; not yet recorded live.
- `render_terrain_3d.py`: `--world` draws the world's rocks, `--cx/--cy` centre the crop; `gz_pose_log.py` logs roll/pitch and `sim_t` (sim time); `z_drift_report.py --sim-time` compares a sim-time estimate against it.
- Planner options for uneven terrain (literature/search, not integrated): mesh_navigation (mesh-based global planners), ugv_nav4d (MLS + 3D traversability), T-Hybrid A* (2D + 2.5D DEM), NNPP, TRG-planner. Practical Nav2 route: graded terrain cost in the costmap + cost-aware planner.
- **rough_terrain run, domain 98, 10 waypoints (true gz pose vs Nav2):** Nav2 reported 5 goals SUCCEEDED (to (12,0)) plus 1 timeout and 4 aborts, but the true Gazebo pose never left x 3.5–4.4 m, z 0.96–1.08 m (max |roll| 7.4°, |pitch| 7.3°) over 620 s. The SLAM pose had drifted ~8 m, so the "successes" are not real progress. Same SLAM-drift caveat applies to earlier SLAM-frame goal counts on the hills. Not README material; check ground truth before quoting any terrain goal count.
- `config/nav2_params_smac2d.yaml` (SmacPlanner2D, `cost_travel_multiplier: 2`) is an untested A/B variant of `nav2_params.yaml`; select with `ROSNAV_NAV2_PARAMS`. The blocking cloud is still binary, so graded terrain cost into the costmap is the open step.

### 42.y Heightmap orientation, 4WD on terrain, mesh planner (2026-12-14)

- **Heightmap orientation:** Gazebo draws the heightmap image with row 0 at **+y**. `gen_rough_terrain.py` assumed -y, so all 70 rocks/trees of `rough_terrain` floated or were buried, and `render_terrain_3d.py` drew the terrain mirrored. Both fixed; `test/test_rough_terrain_props.py` keeps props on the ground. Earlier `rough_terrain` runs and clips used the misplaced props.
- **Cause of a stall on uneven ground:** only the rear wheels were driven, with frictionless fixed front balls at the same height; the drive wheels could spin while odometry counted distance. Terrain worlds now set `ROSNAV_4WD=1` (`ROSNAV_4WD=0` restores 2WD). One run per setting on the same route: 2WD stuck after 3 of 10 waypoints, 4WD reached 10/10. Not yet tested with Nav2/SLAM (skid turning changes wheel odometry), nor on `ramp_park`.
- **Mesh planner:** `mesh_navigation` built outside the repo (`~/mesh_ws`). Dijkstra planned on a mesh of the heightmap; CVP failed (patience exceeded). The robot followed that route steered by the Gazebo true pose, not by Nav2, SLAM or the mesh controller. `scripts/mesh_route.py --goal=x,y` rebuilds the mesh, plans, compares with the straight line and prints the `--points` string for `gt_waypoint_drive.py`.

## 43. Convoy / leader-follower swarm (2026-11-07)

`scripts/leader_follower.py`, enabled by `multi_robot.launch.py follow:=true` (use `explore:=false prebuilt_localization:=static`).

- **Trail in the odom frame.** The leader's breadcrumb trail is stored in its own `odom` frame (continuous) and projected into `map` only when used, so an AMCL/SLAM correction moves the whole trail consistently instead of teleporting a crumb. Earlier versions kept the trail in `map`: followers chased 5-8 m "jumps" whenever AMCL relocalized.
- **Direct gap-regulated pursuit (`control:=direct`, default).** Pure pursuit on the trail steers each follower; speed = leader speed (feed-forward) + `kp` x gap error (feedback), limited to `accel` m/s^2. Measured in `arena_square`: gap to the leader 1.09 m mean (1.04-1.12) at a 1.06 m target, 0 leader jumps. The older Nav2 goal mode (`control:=nav2`) gave 0.9-4.4 m (stop-and-go).
- **Speed-adaptive spacing.** gap = `spacing` + `speed_gain` x leader speed (capped at 3x), so the convoy stretches as it speeds up.
- **Leader failover.** If the leader's `odom->base_link` stays stale for `leader_timeout` s, the first follower is promoted (seen in a real run when robot1's Nav2 bring-up failed).
- **Formations.** `formation:=column|line|wedge|diamond|echelon|circle` (set live with `ros2 param set /leader_follower formation <name>`). Non-column modes hold leader-relative slots (`formation_slots`/`slot_world`, unit-tested) and glide at `transition_speed` m/s when switched. They drive directly (no planner), so use open floor; the collision monitor is still the safety net.
- **Overlays** (`/convoy/markers`, `/convoy/trail`): green/yellow/red gap lines with the live distance in metres, orange slot markers; `rviz/convoy.rviz` is the matching config.
- **`arena_square` world** (`worlds/arena_square.world`, 30x30 m closed, two off-centre markers to break scan-matching symmetry) with an exact map rendered from the geometry by `scripts/gen_arena_map.py` (`maps/map_arena_square.*`).
- **CBF safety layer (`cbf:=true`, default; `cbf_safe_dist` 0.6 m).** Every follower command (column and formation modes) passes through `cbf_filter` from `cbf_safety_filter.py` with the leader and all other followers as neighbours (finite-difference velocities), so slots can never push two robots inside the barrier distance; an infeasible QP stops the robot. Logged as `CBF robotN: v a->b` (rate-limited). Unique angle: formation slots are a soft goal, the barrier is a hard constraint. Not yet obstacle-aware (robots only); LaserScan points as extra barriers are the next step.
- Tests: `test/test_leader_follower_trail.py` (15).


## 44. Lidar odometry sidecars: KISS-ICP, RKO-LIO & LIO-SAM (2026-11-07)

`slam_nav.launch.py lidar_type:=3d lidar_odom:=kiss_icp|rko_lio` runs a lidar(-inertial) odometry node next to the stack. It publishes `/kiss/odometry` or `/rko_lio/odom` only and never owns `odom->base_link` (RKO-LIO uses its own `rko_odom` frame), so it is safe beside Nav2/SLAM. RKO-LIO is `ros-humble-rko-lio` (apt); the sim cloud has no per-point time field, so `deskew:=false` is required (otherwise every scan is dropped).

**LIO-SAM** (official ros2 branch, built outside the repo in `~/lio_ws`: `colcon build --packages-select lio_sam`) runs with `ros2 launch rosnav_bot lio_sam_sim.launch.py` (after `source ~/lio_ws/install/setup.bash`), config `config/lio_sam_sim.yaml`. Getting it to run on the sim needed four fixes, each a real bug:
1. **Missing fields.** The gz cloud has only x,y,z; `scripts/lidar_ring_time_adapter.py` adds `ring` (from elevation) and `time` (from azimuth) and republishes `/points_lio`.
2. **Stamp at sweep end.** gpu_lidar stamps a cloud at the END of its sweep, LIO-SAM expects the START, so it waited for IMU samples that did not exist yet. The adapter shifts the stamp by `stamp_shift_s` = -0.1.
3. **Malformed record.** The first adapter wrote 22-byte records but declared `point_step` 20 with `time` at an unaligned offset; LIO-SAM read garbage timestamps. Now an explicit aligned 24-byte layout, locked by a unit test.
4. **TF.** With lidar frame == base frame LIO-SAM publishes TF with an empty `frame_id`; it now uses a separate `lio_base` joined to `laser_frame` by a static transform, and its `/tf` is remapped to `/lio_tf` so the robot's `base_link` never gets a second parent. Also best-effort QoS on its odometry topic (`/lio_sam/mapping/odometry`) - the bench subscribes with sensor QoS.

Benchmark (`scripts/benchmark_kiss_icp.sh cafe`, 120 s slow circle, ~11-13 m of ground-truth path, windowed SE(2) alignment to Gazebo ground truth; the script starts KISS-ICP, RKO-LIO and LIO-SAM together):

| estimator | RMSE (m) | final drift (% path) | yaw RMSE (deg) |
|---|---|---|---|
| wheel odom | 0.44-1.11 | 14-28 | 55-74 |
| EKF | 0.19-0.26 | 0.7-3.8 | 0.2 |
| slam_toolbox map->base | 0.19-0.26 | 3-3.3 | 0.3-4.8 |
| **KISS-ICP** | **0.055-0.064** (4 runs) | **0.4-0.6** | 0.7-1.9 |
| LIO-SAM (no loop closure) | 0.082 (1 run) | 1.2 | 4.4 |
| RKO-LIO (no deskew) | 0.107-0.155 (4 runs) | 0.7-2.3 | 1.2-1.6 |

Runs differ because the machine is shared and loaded (the robot's path varies between runs); read the ranking, not the third decimal. KISS-ICP is best and most consistent; LIO-SAM is second but has the worst yaw (the IMU orientation is noisy and the cloud is only ~7 Hz under load); RKO-LIO is third without deskew. The slow flat circle does not exercise the IMU much, so a faster run with sharp turns (or a rougher world) is the fair test for the LIO methods. FAST-LIO2: `Ericsii/FAST_LIO_ROS2` needs a stub `livox_ros_driver2` message package and the same ring/time cloud; not benchmarked (the official repo could not be downloaded reliably on this network).

**Update 2026-11-20 (weave test, LIO retune).** Faster fair test: 0.5 m/s, +-0.8 rad/s alternating every 4 s, cafe, 158 s, bag from the sensor-fusion session. Slow circle (earlier): KISS-ICP 0.052 m APE, RKO-LIO 0.061, LIO-SAM 0.113. Weave: KISS-ICP **0.027 m** (0.40 % drift), RKO-LIO 0.045 (0.33 %), LIO-SAM **diverged (468 m APE)**: `Large velocity, reset IMU-preintegration!` repeatedly, only ~2.6 Hz output under load ~18; wheel odom 5.3 m. IMU/GT clock offset is +0.015 s (fine); the lidar is stamped at sweep end and the adapter shift of -0.1 s is applied once.
- **RKO-LIO frames (bug).** `slam_nav.launch.py` forced `imu_frame`/`lidar_frame` = `base_link`, ignoring the real mounts (imu_link +0.05 m up, laser_frame 0.1 m forward / 0.25 m up). The overrides are dropped; rko_lio now takes the frames from the message headers + TF (the benchmark script already did, 0.061 vs the forced-frame path not scored). Launch description loads (86 entities); not re-benchmarked live.
- **LIO-SAM retune** (`config/lio_sam_sim.yaml`): IMU noise derived from the gz IMU in `urdf/imu.xacro` (gyro 0.0002 rad/s, accel 0.017 m/s^2 per sample at 100 Hz, no bias model) -> continuous-time density = stddev/sqrt(rate): `imuGyrNoise` 2.0e-5 (was 1.56e-3, ~78x too noisy), `imuAccNoise` 1.7e-3, tiny bias walks, `imuGravity` 9.8, `extrinsicTrans` [0.1, 0, 0.2] (laser_frame in imu_link). Offline replay of the weave bag (own domain, no sim, `nice`, rate 0.3, scored with evo vs ground truth): live old config 468 m APE; noise+extrinsic retune 171 m (26 `Large velocity` resets) - still diverging offline, so the cause was the filter inputs, not CPU load.
- **Root cause: IMU orientation yaw offset.** The gz IMU orientation differs from the ground-truth heading by a constant -89.96 deg yaw (roll/pitch match; acc/gyro healthy). LIO-SAM takes its initial guess and deskew attitude from that orientation. `scripts/imu_yaw_relay.py` (launched by `lio_sam_sim.launch.py`, `yaw_deg` 90) republishes `/imu` as `/imu_rot` with only the orientation rotated about z; `imuTopic` is `/imu_rot`. Variants (weave bag, rate 0.3): relay +90 deg **APE 19.2 m, 0 resets** (RPE 1 m 2.9 m; 455 poses); `extrinsicRPY` as a 90 deg yaw instead (also rotates acc/gyro, wrong physically) **264 m, 19 resets** - rejected. Retune alone 171 m, 26 resets. Repeat with the real repo launch (same config, load ~16, scratch-free): **91 m, 2 resets, 259 poses** - the outcome depends on how many scans the loaded machine drops, so read this as 26 resets -> 0-2 resets and APE 171 m -> 19-91 m, not as a stable number. Resets are nearly gone but 19-91 m is still far from KISS-ICP's 0.027 m: scans are still dropped (~455 poses vs ~960 for the other methods), so LIO-SAM stays experimental. The offset is a property of the world/spawn heading of the bag; check `yaw_deg` when the spawn pose changes. The recorded IMU is ~100 Hz mean (15845 msgs / 158 s here, median step ~12 ms in the fusion check); LIO-SAM has no imuRate parameter, it integrates by timestamp, so nothing rate-dependent needed changing (noise densities were computed for 100 Hz; 83 Hz changes them by <10 %).
- **Detection (`tools/lio_doctor`).** `IMU_YAW_OFFSET` (ERROR if the circular mean of IMU yaw minus `--ref-odom` yaw exceeds 5 deg, `IMU_YAW_NOISY` if its std does) catches this offset automatically, and `--preflight` marks LIO-SAM DEGRADED while KISS-ICP stays READY; fix is `scripts/imu_yaw_relay.py` (`yaw_deg`), not `extrinsicRPY`.
- **Recommendation.** KISS-ICP is the best/default candidate (lowest error, most robust, no IMU needed); RKO-LIO is a sound second; LIO-SAM stays experimental. No launch default changed.
- **VIO decision.** Not worth it here: the robot has a 16-ring lidar and KISS-ICP already reaches ~3 cm; revisit VIO for camera-only robots.

### 44b. VIO trial (2026-11-20)

Tried visual-inertial odometry on the cafe weave (0.5 m/s, +-0.8 rad/s every 4 s, 150 s, live, headless): ORB-SLAM3 RGB-D-inertial, ORB-SLAM3 RGB-D without IMU, and RTAB-Map `rgbd_odometry` (camera only). Run: `scripts/vio_trial.sh 150` (needs the bare-metal `~/orb_slam3_ws` build, `LD_LIBRARY_PATH=$HOME/.local/lib`; configs `docker/orb_slam3/params/rosnav_rgbd_imu.yaml` with Tbc from the URDF, `rosnav_vio_trial_ros_params.yaml`).

| estimator | APE RMSE vs /gt_odom | note |
|---|---|---|
| KISS-ICP / RKO-LIO (ref) | 0.027 / 0.045 m | same weave type |
| ORB-SLAM3 RGB-D-inertial | 1.22 m | crashed ~17 s in (Sophus NaN in IMU integration) |
| ORB-SLAM3 RGB-D (no IMU) | 1.72 m | crashed ~43 s in (heap corruption) |
| RTAB-Map rgbd_odometry | 0.93-3.08 m (2 runs) | tracking lost during turns (quality 0) |

Verdict: no VIO produced a usable trajectory here, so it does not help this robot. Likely causes (not isolated): 6-10 Hz camera under heavy machine load, fast yaw weaving, a flat textureless cafe, untuned IMU noise. Lidar odometry is 20-100x better and already present; VIO would only matter for camera-only robots, and ORB-SLAM3/OpenVINS/VINS-Fusion are GPLv3 (sidecar only). Not tried: OpenVINS, VINS-Fusion, RTAB-Map with IMU-assisted odometry, a slower weave. Data: `~/fusion_tools/shared/rosnav/vio/`.

### 44c. LIO live check, relay auto-calibration, adapter speed, map guard (2026-11-20)
Live headless cafe run (domain 93), `lidar_type:=3d` + `lio_sam_sim.launch.py`, checked with `lio_doctor`, `nav2_doctor`, `localization_accuracy_bench.py`.
- **The IMU yaw offset is not a constant of the sim.** The relay's fixed +90 deg (from the -90 deg weave bag) was wrong live: raw `/imu` yaw matched `/odom` yaw (86.9 vs 87.2 deg) and `lio_doctor` flagged `/imu_rot` +89.4 deg off. `scripts/imu_yaw_relay.py` now **measures** it: `auto_cal` pairs each IMU sample with the odom sample nearest in *time* (the latest-received odom lags seconds when the machine is loaded, which gave a bogus -48 deg once), takes the circular mean over `cal_samples` (100), accepts it only if the std is under `cal_max_std_deg` (5), else keeps `yaw_deg` (default 0 = pass-through). Fresh start: +0.0 deg.
- **Calibrate on a fresh start.** Wheel odom is only a yaw reference while the wheels do not slip: after the robot was driven into a wall (Gazebo true yaw -90.0, odom -59.5) the calibration read +156 deg. Start LIO right after the sim, before driving.
- **Adapter speed.** `lidar_ring_time_adapter.py` took 130 ms per 28.8k-point cloud (capped at ~7 Hz): the time was `m.data = bytes`, which rclpy Humble validates element by element. An `array.array('B')` fills it in one call, and `cloud_xyzi` reads the buffer with one numpy view: **130 -> 6-8 ms per cloud**. New `stride` parameter, and a per-10 s log of ms/cloud (read / publish split). The remaining low wall rate (LIO odometry 2-3 Hz) was the machine: Gazebo real-time factor swung 0.08-0.93 at load 17-19; at RTF 1.0 the sim itself was fine.
- **`lio_doctor`:** `--tf-topics /lio_tf,/lio_tf_static` (the old static-TF subscriber was VOLATILE, so it could never see latched transforms; it is TRANSIENT_LOCAL now), and `IMU_YAW_OFFSET` prints the exact relay fix `yaw_deg:=+X`. Preflight on `/points_lio` (not raw `/points`): KISS-ICP, RKO-LIO and LIO-SAM all READY. Live, healthy start: score 80/100, `IMU_YAW_OK` (mean -0.3 deg, std 0.4 deg), no TF or drift findings; only `ODOM_RATE_LOW` (2.1 Hz) and `IMU_TIME_OFFSET` -0.07 s.
- **LIO vs ground truth** (bench, spin in place 60 s, true displacement 0 m): LIO-SAM position RMSE 0.142 m, max 0.365 m. Yaw figures from a rotation-only run are not meaningful (the bench's alignment is degenerate without a path); use a path with translation. After a ~5 m drive LIO-SAM and wheel odom ended 0.5 m apart (spot check, wheel odom is not ground truth).
- **Map frame and spawn.** A SLAM map's frame is the robot start frame and AMCL starts at (0, 0, 0) in it (`slam_nav.launch.py:443`), so a map is tied to the spawn it was built from. `rosnav_check map-guard <map.yaml> [--ref-git HEAD]` checks the AMCL start cell, rotation (long axis flipped vs a reference) and size. Its size check is a heuristic: the committed old cafe map is 22 x 10 m because rays leaked through windows, while the real room is 13 x 9.5 m, so the new complete map reads as 56% of it.
- **Cafe remap.** Default spawn (0, -2, yaw -1.57), `explore:=true`, headless: 96% explored, 260 x 190 cells (13 x 9.5 m), closed walls, exploration reported complete. Installed as `maps/map_cafe.pgm/.yaml` (+ `map_cafe.png`); the earlier uncommitted map was the same size transposed (190 x 260), i.e. built from another spawn orientation. With it `nav2_doctor` is HEALTHY (no `AMCL_UNCERTAIN`) and `map -> odom` exists.
- **Not bugs:** the `/imu_rot` and `/points_traversability` "incompatible QoS" warnings came from my own `ros2 topic` commands (reliable subscribers); RViz and LIO-SAM are best-effort. `lio_doctor` `TF_MISSING lio_base/laser_frame` was the missing `/lio_tf` read (above).

### 44d. Weave bench after the relay fix, ray-cast maps, doctor fault checks (2026-11-20)

`PATTERN=weave DUR=150 scripts/benchmark_kiss_icp.sh cafe` (0.5 m/s, +-0.8 rad/s flipping every 4 s, live, headless, machine load 10-14). Result `images/lio_bench/weave_2026-11-20.json`, chart `scripts/gen_lio_bench_chart.py`:

| estimator | RMSE (m) | final drift (% path) | yaw RMSE (deg) |
|---|---|---|---|
| KISS-ICP | **0.25** | 2.1 | 5.7 |
| RKO-LIO | 0.29 | 2.9 | 6.0 |
| LIO-SAM | 8.2 | 85 | 46 |
| EKF / wheel odom | 8.5 / 9.0 | 128 / 103 | 0.6 / 70 |

- **Treat this table as invalid for ranking (found afterwards).** Only 13.8 m of true path in 150 s. The cause was the driver, not walls: `timeout N ros2 topic pub` counts wall seconds, and with the sim at a real-time factor of ~0.2 the turn direction flipped every ~0.8 sim seconds, so the robot jittered in place. Wheel odom/EKF errors (~9 m) come from that jitter. `scripts/drive_pattern.py` now drives on sim time and `benchmark_kiss_icp.sh` uses it for `PATTERN=weave|fig8`; see the rerun below.
- LIO-SAM is better than the earlier weave (468 m, repeated `Large velocity, reset`: zero resets now, the relay calibrated to +0.0 deg), but it still diverges. The cloud arrived at 6.5 Hz under load, so the cause is not settled. KISS-ICP stays the default.
- **Rerun, `PATTERN=fig8` on sim time** (`images/lio_bench/fig8_simtime_2026-11-20.json`): KISS-ICP 0.072 m, RKO-LIO 0.135 m, **LIO-SAM 0.316 m** (6.2 % of path, zero `Large velocity` resets). LIO-SAM no longer diverges, so the relay + noise retune hold. But the ground-truth path is only 5.9 m in 150 s (commanded ~60 m) while wheel odom/EKF report far more, so the robot is mostly stuck (likely against the table/counter near the spawn). Not conclusive: needs a drive pattern verified to cover 30+ m, e.g. record `/gt_odom` and check the path before trusting a run.
- **Valid run, `PATTERN=fig8` with the obstacle guard** (200 s, 62.3 m true path, 13 avoidance turns, `images/lio_bench/fig8_avoid_2026-11-20.json`). Cause of the earlier short paths: the figure-8 drove into table2 (world 2.4, -5.5) and stuck there while wheel odom kept counting; `drive_pattern.py` now turns away from anything < 0.7 m ahead (`avoid:=true`).

| estimator | RMSE (m) | final drift (% path) | yaw RMSE (deg) |
|---|---|---|---|
| EKF | 0.036 | 0.03 | 0.6 |
| slam_toolbox map->base | 0.071 | 0.08 | 1.9 |
| KISS-ICP | 0.133 | 0.17 | 3.5 |
| RKO-LIO | 0.231 | 0.08 | 3.7 |
| wheel odom | 0.51 | 2.1 | 6.2 |
| **LIO-SAM** | **4.03** | **13.7** | **26.7** |

  This supersedes the weave table and the short fig8 numbers above. LIO-SAM is the one real failure: no `Large velocity` resets, relay calibrated to +0.0 deg, cloud 9.3 Hz at 5 ms/cloud, yet 4 m off after 62 m with a 27 deg yaw error. It was fine over 5.9 m, so the error is accumulated drift, not a startup bug. Suspects: the ~70 ms IMU-vs-odometry time offset `lio_doctor` measured (`IMU_TIME_OFFSET`, with the adapter's `stamp_shift_s` = -0.1), and no loop closure.
- **LIO-SAM is fine at real-time speed (2026-11-21, quiet machine, load < 1, sim real-time factor 1.00).** `scripts/lio_stamp_sweep.sh` (LIO-SAM restarted per run, robot still for 25 s, then a fig8 with the obstacle guard, 90 s scored vs Gazebo ground truth, 18-29 m of true path):

| variant (runs) | RMSE (m) | drift (% path) | yaw RMSE (deg) |
|---|---|---|---|
| default config, stride 1, shift -0.1 (4 runs) | 0.24, 0.25, 0.27, 0.25 | 0.07-1.4 | 8.6-9.7 |
| stride 2 / stride 4 (1 run each) | 2.4 / 2.2 | 25 / 46 | 23 / 13 |
| `odometrySurfLeafSize` 0.4 (4 runs) | 0.23, 0.41, 0.58, 8.9 | 1-31 | 8.5-42 |
| shift 0.0 instead of -0.1 (1 run, earlier) | 115 | 1388 | 71 |

  Conclusions: (1) the earlier 4-8 m divergences came from running while the machine was loaded (sim real-time factor 0.07-0.3 and CPU contention), not from the config; (2) the default config is the best and most stable of everything tried, so no config change; thinning the cloud (`stride`) or coarser voxels made it worse; (3) `stamp_shift_s` must stay near -0.1 (0.0 blows up; -0.2 behaved like -0.1 in one run); (4) LIO-SAM's odometry runs at ~5 Hz even at real-time speed (the mapping stage, not the point count) and its yaw error (~9 deg) is still ~2.5x KISS-ICP/RKO-LIO (3-4 deg), so KISS-ICP stays the default. Benchmarks of the LIO estimators are only meaningful when the machine is idle (the bench scripts' load guard exists for this).
- `scripts/world_to_map.py world --spawn X Y YAW --out prefix` builds an exact map from the world's box/cylinder collisions in the robot start frame (flood fill from the spawn, leak check; mesh collisions skipped with a warning). `maps/map_cafe_raycast.*` (14.4 x 10.6 m) shows the explorer-built `map_cafe.*` has ~200 spurious occupied cells (15%, a phantom diagonal wall near y = -1).
- `lio_doctor` gained `CLOUD_STALE` / `IMU_STALE`, `--health-topic /lio_health` (RViz text marker, started by `lio_sam_sim.launch.py`) and `scenarios/lio_faults.yaml` (3/3 faults detected in 1.5-2.2 s with `nav2_fault_inject --check`).

## 45. Distorted SLAM map: cause and fix (written 2026-11-08 from history)

Reconstructed from `EXPLORATION_TESTING_NOTES.md` and commits `cfd6b49`, `7cd34d8`, `63abfac`; the drift mechanism was never fully root-caused, so treat the cause as the best-supported hypothesis.

**Symptom (warehouse, 2026-08-25):** the `map->odom` yaw offset kept growing (146 -> 166 deg in ~15 s) instead of settling. The saved map had long diagonal streaks and warped shelf rows. Nav2 then failed to plan to any frontier and `backup`/`spin` aborted with `Pose Goes Off Grid`, because the costmap no longer matched the real `/scan`.

**Cause (hypothesis):** yaw drift from wheel slip during failed recoveries. Bad poses fed `slam_toolbox` scan matching, which wrote plausible-but-wrong cells and poisoned later matches. No IMU was simulated in the worlds, so nothing corrected the yaw.

**Fixes, in order:**
1. Gazebo IMU system plugin added to every world (`7cd34d8`); `mapper_params_online_async.yaml` retuned; `robot_localization` EKF fuses wheel odom + IMU gyro.
2. Fewer recovery retries (outer `RecoveryNode` 8->4, default BT 6->3) and `explore_nav_stable.xml` (no full spin), so a bad goal fails and is blacklisted before recovery motion corrupts odometry.
3. `mapper_params_online_async_warehouse_stable.yaml`: 7 m scan range, stronger local/loop match responses, narrower loop-search windows, fewer near-duplicate scans. Use it via `slam_params_file:=...`.
4. ORB-SLAM3 bridge rebuilds its grid on drift (`63abfac`).

**How to detect it:** `map->odom` yaw ramping by more than ~100 deg, or a saved PGM with diagonal streaks. Candidate first check for `nav2_doctor`.

**If it returns:** compare `slam_toolbox_mode:=online_sync` and a `do_loop_closing:false` profile; call the `slam_toolbox` map-reset service when recoveries repeatedly fail.

### Fleet cold start (fixed 2026-11-09)

A 3-robot cafe fleet used to reach 1 goal in 240 s and map ~4-13 m2. Two causes, both in the first seconds:

1. **One goal per frontier cluster.** The first lidar view gives one ring-shaped frontier; the coordinator turned each cluster into a single goal, so once it was reached everything counted as "visited". `split_frontier()` now cuts long clusters (rings by angle around the centroid, lines along the principal axis) into ~3 m pieces, each with its own goal; if the only frontier left is marked suspicious it is taken instead of idling.
2. **slam_toolbox only integrates a new scan after real forward travel.** The map seed is a tiny first integration, and the first cold goal can be under 0.5 m away, so the robot barely moves and the map never grows (hand test: rotating changed nothing, driving 2 m forward took the map from 3.6 to 38 m2). While fewer than 3 goals have succeeded, an idle robot with no usable frontier now gets a ~0.8 m open-loop forward nudge on `/<ns>/cmd_vel` (the collision monitor still guards it), at most twice per robot.

After both: cafe, 3 robots, 300 s, exploration finished (0 frontiers left), 28 goals reached, 115 m2. The cafe is a mesh with a door and see-through gaps, so `worlds/cafe.world` has a perimeter fence just outside it; without it lidar rays escape and exploration cannot finish.

## Running the tests

`src/rosnav_bot/scripts/run_tests.sh` runs every unit test with no simulator or GPU: the rosnav tests, then each vendored tool (`nav2_fault_inject`, `slam_doctor`, `nav_explore_eval`) as its own pytest session, and exits non-zero on any failure. Extra arguments go to pytest (`run_tests.sh -k frontier`). There is no dev requirements file and `pytest-timeout` is not installed, so `pytest --timeout=...` fails with an unrecognised-argument error; bound a run with the shell instead: `timeout 500 python3 -m pytest src/rosnav_bot/test -q` (or `timeout 500 src/rosnav_bot/scripts/run_tests.sh`). It sources `/opt/ros/humble` or `jazzy` if ROS is not already sourced. Tests needing an optional package (rclpy, OpenCV, matplotlib) skip with a reason. `--group exploration|navigation|tools|other|fault_inject|slam_doctor|explore_eval` runs one slice. CI runs 12 parallel checks (build + colcon tests, five static checks from `check_static.py`, four rosnav test slices, and the three tool suites) so a failure names the area. The slices together cover every test once (`other` is the catch-all). `check_static.py --only closure` flood-fills every box-built world from its spawn point and fails if it reaches the outside (mesh/include worlds and the open outdoor worlds skip); it found open corridor ends in `hospital` and `office`, now closed with a wall segment each. Checked in a clean `ros:humble` container on 2026-11-09: 324 tests pass (220 rosnav, 33 + 23 + 48 tools).

## 46. Multi-robot SLAM landscape (2026-11-11, from papers, not our runs)

SKiD-SLAM ([arXiv 2505.08230](https://arxiv.org/html/2505.08230v3), SPARO Lab, Inha; ICRA 2025 field-robotics workshop) is distributed multi-robot LiDAR SLAM: SOLiD descriptors find loop candidates, KISS-Matcher aligns scans globally (no initial guess), small_gicp refines, pairwise consistency maximization keeps mutually consistent loops, then one factor graph merges maps. Code release unconfirmed. Its paper compares only against DiSCo-SLAM and DCL-SLAM (not Swarm-SLAM / Kimera-Multi).

ATE in metres, robot alpha / beta (paper Table II; column mapping inferred from a flattened table):

| Method | Aerial (GRACO) | Underground (GEODE) | Off-road (GEODE) | Planetary |
|---|---|---|---|---|
| DiSCo-SLAM | 0.89 / 131 | 0.75 / 16.9 | 0.14 / 46.6 | 0.14 / 40.9 |
| DCL-SLAM | 7.95 / 39.6 | 0.32 / 5.55 | 0.29 / 0.31 | 0.12 / 1.85 |
| SKiD-SLAM | 1.19 / 1.06 | 0.34 / 0.40 | 0.30 / 0.93 | 0.20 / 1.05 |

SKiD-SLAM is not best everywhere; its point is that *both* robots stay accurate. Planetary scan registration success 86.4% vs 76.8% (V-GICP); descriptor sharing ~5.5 MB vs 122 MB (Scan Context) vs ~6 GB (LiDAR Iris) over a ~30 min park run; descriptor latency <0.06 s at 30 m (Scan Context 1.5 s).

Other systems: [Swarm-SLAM](https://arxiv.org/abs/2301.06230) (ROS 2; ours as `slam_algo:=cslam`), Kimera-Multi (distributed metric-semantic), maplab 2.0 (multi-modal, multi-robot), HERCULES (2 UAV + 2 UGV benchmark), DiTer++ (multi-session multi-modal dataset). Not comparable with our numbers: ours is Gazebo coverage % / map ATE (`nav_explore_eval`), theirs real-lidar trajectory ATE. A common benchmark needs a dataset replay through `cslam` (open item, `todo.md` D).

### Nav2 Route Server graph (2026-11-13)
`nav2_route` is installed on Humble. `scripts/map_to_route_graph.py maps/map_cafe.yaml -o maps/route_cafe.geojson`
builds a lane graph from any saved map: nodes on a grid where free-space clearance >= 0.45 m (so lanes run
mid-aisle), 8-neighbour lanes that keep that clearance, largest connected component only, bidirectional.
`config/route_server.yaml` (DistanceScorer) loads it; verified: route_server configures/activates and loads
`route_cafe.geojson` (159 nodes / 476 lanes). Wired via `route_graph:=` (below) and driven by a goal in sim.
Launch: `slam_nav.launch.py route_graph:=auto` (or a GeoJSON path) starts `route_server` + its lifecycle manager;
`auto` = `maps/route_<world>.geojson`, skipped with a log line if the file is missing. Route Server starts under `slam_nav.launch.py` and answers `compute_route` (sim-verified 2026-11-14).

### Would C++ speed up the explorer? (measured 2026-11-14)
The Python explorer's cost is two per-cell Python BFS loops (`_reachable_mask`, `_path_distance_map`), not the numpy parts.
Times on the cafe map (198x447) / a 16x larger map (792x1788): Python BFS 111 ms / 1.9 s; C++ BFS 0.9 ms / 10 ms;
scipy `ndimage.label` (reachability) 7 ms / 11 ms; scipy `csgraph` distance map 30 ms / 461 ms.
Done: `_reachable_mask` now uses `ndimage.label` (identical result, unit-tested vs a BFS). Open: the distance map is where
C++ would still win ~50x on big maps; a full 1800-line port is not justified.
Done too: `src/pathdist.cpp` -> `librosnav_pathdist.so` (built by CMake, loaded via ctypes in `frontier_explorer.py`,
falls back to the Python BFS if the library is missing). `_path_distance_map` end to end incl. list->numpy: cafe 218 -> 4.2 ms,
16x map 3632 -> 67 ms (~52x), results identical (unit test compares both paths). Needs `colcon build` + sourced install.

### rotation_shim and graceful controllers, first sim run (2026-11-14)
Cafe, `navfn`, 3 fixed goals, one run each, load ~10 (not a quiet machine, so read speeds as relative only):
dwb 3/3 (0.107 m/s, 0.33 m err), graceful 3/3 (0.081, 0.30), rotation_shim 3/3 after the fix below (0.054, 0.27; goal 3 took 73 s).
Bug found: `nav2_params_rotation_shim.yaml` had RPP `use_rotate_to_heading: true` under the shim; with it, goal 1 aborted
('Failed to make progress', 8 recoveries, 0.004 m/s). Set to false: the shim owns the in-place turn.

Route Server follow-up (2026-11-14): `scripts/route_goal.py` (`ros2 run rosnav_bot route_goal.py --ros-args -p goal_x:=.. -p goal_y:=.. [-p follow:=false]`)
calls `compute_route` (goal pose snapped to nearest node, start from TF), publishes `/route_path`, then sends it to `follow_path`.
Verified in sim 2026-11-14 (cafe, `route_graph:=auto`, load 7.5): goal (2.0,-1.0) -> route 2 nodes / 21 poses in 8 ms, `follow_path` SUCCEEDED in ~8 s. Humble's ComputeRoute result has no `error_code` (failure = aborted status). 
Long goal (2026-11-14, cafe, (0,0) -> (-11,-4), 11 nodes / 229 poses, load 15-22): with `safety:=true` `follow_path` ABORTED ('Failed to make progress') after our `collision_monitor.py` latched STOP at min_range 0.42 m; with `safety:=false` it SUCCEEDED in ~140 s. Cause: graph lanes keep >= 0.45 m clearance but the launch's monitor stop distance is 0.42 m (laser-to-obstacle, front 120 deg), so lanes through tight spots trip it. Note the launch uses stop 0.42 / slow 0.6 / 120 deg, not the 0.30 / 0.70 in `nav2_collision_monitor.yaml`. Tried a 0.60 m-clearance graph (149 nodes, `map_to_route_graph.py --clearance 0.60`): still ABORTED with one STOP latch, so lane clearance is not the whole story (hypotheses: STOP latch not releasing while the controller keeps commanding, or load 20+ starving the loop). Not resolved.

### Nav2 collision monitor comparison setup (2026-11-14)
`config/nav2_collision_monitor.yaml` mirrors our `collision_monitor.py` (stop ~0.30 m, slowdown ~0.70 m x0.40, /scan,
cmd_vel_nav -> cmd_vel_safe). Verified only that `nav2_collision_monitor` configures with it and creates both polygons;
not wired into a launch or compared in sim.

### Benchmark load guard (2026-11-14)
All `benchmark_*.sh` source `scripts/bench_load_guard.sh` and refuse to start when the 1-min load average exceeds
`BENCH_MAX_LOAD` (default 8); `BENCH_LOAD_FORCE=1` overrides with a warning. `benchmark_nav_matrix.sh` default combos now also
include `navfn:rotation_shim` and `navfn:graceful`.

### Offline RL vs classical local control (2026-11-15)
`scripts/eval_rl_policy.py` runs seeded start/goal/obstacle episodes on `ScanNavEnv` (maze map, goals <= 3 m, 100 episodes) for the
trained PPO policy, a go-to-goal P-controller and LQR tracking the straight start->goal line. PPO trained 200k steps with
`--goal-max-dist 3.0` (`runs/rl/ppo_maze`, gitignored): success 99%, 24% of episodes had a collision (blocked step), mean 130 steps;
P-controller 84% / 16% / 55 steps; LQR 84% / 17% / 64 steps (re-measured 2026-12-01 with `v_ref` 0.35; the default is now 0.42 and this eval was not re-run; the earlier 46 steps came from an LQR that ran above its `v_ref`). The earlier unrestricted-goal model (`ppo_scan_nav_maze2`) got 5%. So PPO reaches the goal more reliably but 2-2.4x slower. Kinematic env
only (no Gazebo, no dynamics, static stamped obstacles) - not evidence it works on the robot.

### MPC analytic gradients (2026-11-15)
`mpc_core.py` now hands SLSQP the exact cost gradient (adjoint through the unicycle rollout) and the clearance-constraint Jacobian
(`MPCConfig.analytic_grad`, default True; False = old finite differences). Same trajectories, ~4x faster per solve (median ms,
fd -> analytic): straight 10.9 -> 2.8, sine 16.8 -> 3.8, static obstacle 29.0 -> 6.5 (p95 163 -> 39), moving obstacle 21.2 -> 5.2.
Unit tests compare both Jacobians to finite differences. A C++ port is not needed at these times (10 Hz budget = 100 ms).

## 47. Social navigation among pedestrians (2026-11-17)

Goal: Nav2 that predicts where people will be instead of only reacting to them. Everything below is offline (numpy / PyTorch) unless it says otherwise; the Gazebo/Nav2 side-by-side is built but **not yet run** (see Open).

**Pieces** (all in `src/rosnav_bot/scripts/`, none committed yet):
- `social_nav_core.py`: constant-velocity prediction, reactive / predictive / `RiskPlanner` (Monte Carlo joint collision probability + progress + commitment, no hard reject), a speed/brake safety filter, and the metrics (collision rate, clearance, personal-space intrusion seconds, smoothness, time).
- `train_ped_predictor.py`: social-attention transformer (agents attend to each other, residual over constant velocity), 8 observed steps -> 12 predicted at 0.4 s, up to 24 agents. Trains on synthetic social-force crowds or real ETH/UCY (`--real_root ... --heldout <scene>`, `--init` to fine-tune). `loo_real.sh` runs all five leave-one-scene-out splits.
- `conformal_calibrate.py`: split-conformal radii per horizon step (idea from GenSafeNav, CoRL'25): the 90% error quantile on held-out windows replaces a hand-set "uncertainty grows with time" guess. Synthetic: 0.12 m at 0.4 s -> 4.56 m at 4.8 s.
- `social_force_core.py` + `social_force_peds.py`: human-looking Gazebo pedestrians (A* routes on the map, wall/person/robot forces, pauses, pairs, hesitation, distracted walkers), lidar-visible collision cylinder, ground truth on `/social_peds/gt`, RViz markers on `/social_peds/markers`.
- `social_nav_node.py`: tracker JSON -> predictor -> `/social_nav/predicted_paths` + a keepout mask whose discs widen with lookahead; optional CBF safety layer (`use_cbf:=true`, reuses `cbf_safety_filter.cbf_filter`). The learned output never drives the motors: it only shapes the costmap, and the CBF clamps `cmd_vel`.
- `ped_tracker_core.py`: Kalman multi-person tracker with Hungarian assignment (survives short occlusions). Unit-tested; **not** tried with YOLO on simulated people.
- `social_metrics.py`, `benchmark_social_nav.sh` (`plain | cv | learned`, load-guarded, exact-PID cleanup, `RVIZ=1` to watch), new launch arg `dynobs_pipeline:=none|cv|external`.
- `render_social_demo.py`: matplotlib video of the offline model (`images/social_nav_demo.gif`): hospital map, 12 social-force people, learned + constant-velocity predictions, and a **differential-drive** robot (unicycle: turns toward the planner's direction before driving, body + two wheels + heading arrow, simulated 2D lidar fan, live v / w / wheel speeds). It is a rendering of the model, not Gazebo. **Controller in the demo:** `social_nav_core.RiskPlanner` (25 headings x 4 speeds = 100 candidate velocities, cost = goal distance + progress + commitment + wall clearance + Monte Carlo collision risk + personal-space intrusion, uncertainty from conformal radii), then `safety_filter` (speed cap, linear brake near people); the planner picks a holonomic velocity and a proportional heading controller (`w = clip(3 * heading error, +-1.8 rad/s)`, turn in place when more than 1.1 rad off) makes the diff-drive follow it. This is NOT a Nav2 controller. In the Nav2 integration, Nav2's own controller (dwb / mppi / rpp, chosen by `controller:=`) keeps driving; `social_nav_node.py` only adds predicted-path cost to the costmap and, with `use_cbf:=true`, clamps `cmd_vel` through the CBF filter.

**Predictor, real data** (ETH/UCY from `StanfordASL/Trajectron-plus-plus`, MIT; leave-one-scene-out, ADE in m, synthetic-pretrained then fine-tuned 12 epochs):

| Held-out | Constant velocity | Learned |
|---|---|---|
| eth | 1.044 | 1.027 |
| hotel | 0.249 | 0.347 |
| univ | 0.593 | 0.529 |
| zara1 | 0.477 | 0.418 |
| zara2 | 0.363 | 0.321 |

Better on univ/zara1/zara2 (about 10-12%), worse on hotel and no real gain on eth. Only ~4k training windows per split, so it overfits fast; synthetic-only weights do not work zero-shot on real data (ADE 1.0-2.0 m). Synthetic social-force test: ADE/FDE 0.95 / 2.06 m vs constant velocity 1.50 / 3.32 m.

**Planner, social-force crowds** (`eval_learned_planner.py`, 8 pedestrians, 20 seeds; robot also repels pedestrians):

| Planner | Collisions | Success | Intrusion s |
|---|---|---|---|
| reactive | 55% | 100% | 10.5 |
| constant-velocity predictive | 20% | 100% | 5.5 |
| learned predictive | 20% | 100% | 4.0 |
| risk planner + CV prediction | 10% | 100% | 4.3 |
| risk planner + learned prediction | 10% | 95% | 3.3 |

Findings: a hard-reject risk planner with hand-set uncertainty avoided collisions only by stalling (12-25% success); progress + commitment terms (idea from QFN-Go1) and conformal sigma (scaled 0.5) fixed that. Results move a lot with seed count (the same planner showed 25% and 38% collisions at 12 vs 8 seeds), so treat single digits as noise. The 16/24-pedestrian rows are in the §47.3 planner sweep. Rerun 2026-11-28 after the `sigma_scale` fix with `--weights outputs/ped_predictor_n24.pt`: all five rows above reproduced.

**Open:** (1) Gazebo/Nav2 comparison (`benchmark_social_nav.sh hospital plain cv learned`) never ran: the shared machine stayed above the load-8 guard. (2) Inference latency (`bench_ped_predictor.py`) not measured cleanly. (3) Crowds larger than 12 and real-data training on all scenes together. (4) YOLO + depth detections feeding the tracker. (5) **Fixed (2026-11-28):** walking pedestrians from `social_force_peds.py` tipped over and flew. Cause: the bridged `/world/<world>/pose/info` has empty `child_frame_id`, so the script never read a pose, assumed yaw 0 and sent unrecoverable body-frame commands. It now reads each model from a PosePublisher on `/model/<name>/pose` and `level_twist` holds height and tilt. Headless `crowd.world`, 6 pedestrians: pose feedback alone 5/6 failed in 90 s; with `level_twist` 0/6 failed in 240 s (max tilt 0.12 rad, z 0.00..0.04 m). Not rerun with a robot in the world. The static primitive people in `crowd.world` do show up in the robot's `/scan`.

Sources: [DRA-MPPI](https://arxiv.org/html/2506.21205v2), [C2U-MPPI](https://arxiv.org/pdf/2501.08520v2), [GenSafeNav](https://arxiv.org/abs/2508.05634v1), [OpenTraj](https://arxiv.org/pdf/2010.00890), [HuNavSim](https://github.com/robotics-upo/hunav_sim).

### 47.1 Everything found along the way (web search, repos, datasets, people)

**What the web searches turned up** (2026-11-17; snippets read, full papers mostly not):
- Predictive MPPI for crowds: [DRA-MPPI](https://arxiv.org/html/2506.21205v2) (Monte Carlo joint collision probability inside the MPPI cost, mitigates the freezing-robot problem; no ROS 2 / Nav2 implementation found), [C2U-MPPI](https://arxiv.org/pdf/2501.08520v2) (chance constraints + layered obstacle representation), [learned barrier functions from motion prediction](https://arxiv.org/pdf/2601.10233), CBF-guided flow-matching + MPPI (UW SHARC 2025 poster). Nav2's own MPPI obstacle critic is meant for near-collision only, there is no built-in pedestrian-prediction costmap layer.
- Nav2 social costmap layers: [robotics-upo/nav2_social_costmap_plugin](https://relatedrepos.com/gh/robotics-upo/nav2_social_costmap_plugin) (no trajectory prediction), Nav2CAN (2023), vefak/CustomCostmapPlugin-SocialNavigation (Unity-fed, simulation tool), a Politecnico di Torino thesis putting the Social Force Model into MPPI as a critic.
- 2025-26 prediction research without a confirmed Nav2 plugin: SocialNav-Map (arXiv 2511.12232), FALCON (2409.13244), NavThinker (2603.15359).
- Pedestrian simulators: HuNavSim (ROS 2, Gazebo Classic wrapper only), pedsim_ros2 (Humble, social force), TempleRAIL pedsim_ros_with_gazebo (Noetic), Arena 3.0 / Arena 4 (ROS 2, Nav2, social navigation benchmark). No ready crowded hospital/cafe/mall Gazebo world found.
- Gazebo actors: native `<actor>` skeleton animation (.dae/.bvh) exists, but **no source confirmed an actor is detected by a lidar in gz-sim**; the known fix (actor_collisions) is Gazebo Classic only. That is why `social_force_peds.py` uses kinematic models with a collision cylinder instead.
- Datasets/loaders: ETH/UCY raw files ship in `StanfordASL/Trajectron-plus-plus` (MIT, `experiments/pedestrians/raw`, columns frame/id/x/y, 0.4 s step, leave-one-scene-out folders); trajdata (NVlabs) loader; OpenTraj benchmark; SCAND (robot teleop demonstrations, CC BY 4.0 listed, not verified) and JRDB (robot-perspective) not downloaded. Standard window: 8 observed + 12 predicted steps at 2.5 FPS.
- Transformer predictors with public code (no checkpoints confirmed): Trajectory-Transformer (Giuliari), MTN, TUTR, PPT (ECCV'24), LMTraj (CVPR'24).

**Repos inspected** (cloned to `~/inspiration/`, outside this repo):
- `Arthur1117/QFN-Go1-Dynamic-Navigation` (Nav2 MPPI, 7 dynamic obstacles, CV/CA/STOP/REV multi-model prediction, time-indexed risk, **monotonic crossing commitment**): the commitment idea fixed the risk planner's stalling here. Not yet used: multi-model (CA/STOP/REV) prediction.
- `pavansai018/crowd_aware_safe_navigation` (GenSafeNav, CoRL'25): DR-SPAAM lidar person detection -> SORT -> predictor with **conformal calibration (DtACI)** -> RL decider. Source of the conformal-radii idea (we use a one-shot split-conformal quantile, not the online adaptive version).

**People search** (`~/people_search/`, standalone, OpenAlex + `gh`, 5 offline tests): 6 queries, up to 300 works each, ~6100 people ranked by relevant works / recency / citations. Top of the list: Haifeng Sang, Wangxing Chen, Zishan Zhao (Shenyang Univ. of Technology, pedestrian trajectory GCN papers, tied because they co-author the same works), Xuesu Xiao (George Mason, SCAND), Joydeep Biswas (UT Austin), Rohan Chandra (UVA), Amirreza Payandeh and Daeun Song (GMU), Cesar Cadena (ETH Zurich). Limits: publication activity only, GitHub matched by exact name, the "ViNT NoMaD general navigation model" query returned 0 works (replaced by looser queries), only the top 10 of the "visual navigation foundation model" query were checked for relevance.

**Process findings:** (1) three heavy numpy/torch jobs at once pushed load to 47 and made timing meaningless: run one at a time with `OMP_NUM_THREADS` set. (2) New scripts need `chmod +x` or `ros2 run` says "No executable found". (3) The Gazebo Python transport bindings clash with the protobuf version, so pedestrians are driven over `ros_gz_bridge` + `VelocityControl` and read back from `/world/<w>/pose/info`. (4) Another ROS session shares this machine and often keeps load above 8, which blocked the live Nav2 benchmark.

### 47.2 Web research, 2026-11-18 (what the field does, and what it means for this stack)
- **Learned predictor + MPC/RL planner + a safety filter on top is the common pattern** (2025-26): spatio-temporal Transformer predicting pedestrians feeding an MPC whose horizon an RL policy picks (arXiv 2603.00507); Social-Implicit predictor in MPC on a real robot (SciTePress 2025); Safe-SAGE with a Poisson safety filter plus a CBF filter (arXiv 2603.05497); SoNIC pairs *adaptive* conformal inference with constrained RL (arXiv 2407.17460). Our stack matches the shape (predictor -> risk planner -> CBF/watchdog) and the adaptive-conformal idea is now in `online_conformal.py`.
- **ETH/UCY protocol:** 8 observed + 12 predicted frames, reported as minADE/minFDE over K=20 samples. Our numbers are single-mode ADE/FDE, so they are NOT comparable to published tables. That is why `predictor_multimodal.py` reports minADE@K. Newer predictors are diffusion/transformer hybrids (IntDiff ITSC 2025, CDDM 2025 distillation for speed, GeoTDM). DICE warns that some earlier tables leaked future paths into inputs, so quote paper numbers with care. Published leave-one-out averages (best-of-20, per the GUIDE-CoT table, sample count not stated there, so check the original papers): Trajectron++ ~0.31/0.52 m ADE/FDE, MID ~0.31/0.54, SocialVAE ~0.21/0.33, LED ~0.21/0.33 (second search could NOT confirm these two against the SocialVAE/MoFlow papers; SocialVAE reports both a plain and an FPC variant, so check Table 1 of arXiv 2203.08207 / 2503.09950 before quoting). Protocol confirmed: leave-one-out, mean of the best-of-20 per trajectory. Our single-mode val-selected LOO ADE averages ~0.53 m, so we are not competitive with these and should not claim to be.
- **Navigation foundation models:** ViNT (CoRL 2023), NoMaD (diffusion policy, ICRA 2024), CityWalker (CVPR 2025, trained on web walking videos, 77.3% real-world success vs ViNT 62.5%, Apache-2.0 code), NavFoM (ICLR 2026, 8M samples across quadrupeds/drones/wheeled/vehicles). A 2025 follow-up reports that injecting depth beats CityWalker, a hint that RGB-only models leave range information unused (our lidar-based safety layer covers exactly that).
- **Takeaway:** the defensible claim of this stack is the integration layer (tracking, uncertainty, risk planner, watchdog fallback, A/B replay), not a foundation model. Open questions for any learned-navigation vendor: how action labels are obtained from video (CityWalker: pseudo-labels from off-the-shelf visual odometry on 2000+ hours of walking video, then a small expert fine-tune), and how the safety layer behaves when the model is out of distribution.

### 47.3 Measured results, 2026-11-17/18 (offline unless stated)
- **Latency (CPU, one thread):** predictor p50 / p95 = 0.95 / 2.2 ms (4 agents), 1.15 / 1.6 ms (12), 1.24 / 2.6 ms (24). Not a bottleneck at the 2.5 Hz prediction rate.
- **Real ETH/UCY, leave-one-scene-out, val-selected epoch, weight decay 1e-3, dropout 0.2:** ADE CV vs learned: eth 1.044 vs 1.037, hotel 0.249 vs 0.347, univ 0.593 vs 0.535, zara1 0.477 vs 0.416, zara2 0.363 vs 0.316. The extra regularisation changed little versus the earlier run; hotel is still worse than CV.
- **Hotel gate (`predictor_gate.py`):** the val split of a leave-one-scene-out folder never contains the held-out scene, so a val-fitted gate cannot see hotel's regime. An online causal gate (compare learned vs CV on windows whose 12-step future already happened) can: hotel 0.248 (CV 0.249, learned 0.347); agent-weighted overall 0.477 (learned 0.480, CV 0.529). Slightly worse on eth (1.060 vs 1.037, warm-up on 364 agents).
- **Multimodal best-of-K (`predictor_multimodal.py`, K=20 heads, relaxed winner-takes-all):** zara1 minADE/minFDE@20 = 0.180/0.327 vs CV-with-noise 0.246/0.456 (real gain, ~27%); hotel 0.145/0.225 vs 0.137/0.234 (no gain over noise). Endpoint spread 1.7 m vs 1.6 m, so part of the gain is coverage. Not comparable to published tables (different training, single scene, K=20 on our own split).
- **Planner sweep, 10 seeds, 30-40 s episodes, collision % / success %:**

| planner | 16 peds | 24 peds |
|---|---|---|
| reactive | 100 / 70 | 100 / 20 |
| CV-predictive | 70 / 80 | 80 / 50 |
| learned-predictive | 60 / 70 | 80 / 40 |
| CV-risk | 60 / 50 | 50 / 10 |
| learned-risk | 10 / 70 | 30 / 20 |

  learned-risk is best on collisions and personal-space time at both sizes (intrusion 8.3 s / 5.3 s vs 22.9 s / 33.7 s reactive), but at 24 pedestrians its success is only 20% (it is cautious and slow, 39 s mean time), the same as reactive. 10 seeds means wide error bars (one seed = 10 points). Rerun 2026-11-28 after the `sigma_scale` fix (`ped_predictor_n24.pt`): every row reproduced except the two risk rows at 24 (CV-risk success 30 -> 10, learned-risk collisions 20 -> 30, intrusion 6.9 -> 5.3 s), shown here with the new values.
- **Density plot (`assets/social_nav/density_sweep.png`, 3 seeds, 8 s):** collision % reactive 33 / 33 / 100 / 67 at 4 / 8 / 16 / 24 pedestrians; predictive and risk-aware 0 at every size. No planner reaches the goal in 8 s, so a 0 is not the 30-40 s table above: share of the gap closed at 4 / 8 / 16 / 24 is reactive 57 / 53 / 31 / 38 %, predictive 61 / 60 / 50 / 28 %, risk-aware 58 / 44 / 19 / 10 % (the risk planner buys its 0 partly by closing less of the gap as the crowd grows). Rerun 2026-11-27 with `simulate(planner, 'crowd', seed, max_t=8.0, n_crowd=n)`, seeds 0-2; `social_nav_core.py sweep` runs only reactive and predictive, with different defaults.
- **`RiskPlanner` futures vs Gaussian samples (offline, 24 pedestrians, 3 seeds, 6 s, 8 samples):** Gaussian collisions 0/3. Passing `futures` with a second mode (half the samples follow the true velocity, half go perpendicular) raised that to 1/3. Neither reached the goal in 6 s. So a side mode that the people do not actually take makes the planner worse on this short bounce, and the `futures` argument is what the planner samples (unit test: a future sitting on the goal line pushes the chosen velocity off +x).
- **Online gate warm-up:** `OnlineGate.min_n` default is now 12 (one horizon), down from 40. The eth 1.060 vs 1.037 number above was measured at 40 and has not been re-run.
- **Risk variants, same 24-pedestrian crowd, 8 seeds, 20 s, 12 samples, `sigma_scale` 0.5, constant-velocity futures, safety filter on** (`python3 social_nav_core.py compare`). Success is inside 0.3 m of a 10 m goal. Progress is the fraction of that gap closed. Stall is time spent under 0.05 m/s. Rerun 2026-12-10, after `sigma_scale` was actually applied (the 2026-11-20 table was the bug: the scale was ignored unless conformal radii were passed, so that table is not this planner).

| variant | collision | success | timeout | stall s | progress | mean speed | path m | intrusion s | clearance m |
|---|---|---|---|---|---|---|---|---|---|
| risk (any-time hit) | 50% | 12% | 88% | 1.1 | 0.59 | 0.55 | 10.9 | 6.8 | 0.02 |
| discount (hit weight 1 → 0.15) | 75% | 12% | 88% | 2.8 | 0.70 | 0.47 | 9.2 | 11.0 | -0.23 |
| adapt (risk weight ×0.25 when every move is ≥0.4) | 50% | 12% | 88% | 1.0 | 0.59 | 0.55 | 10.9 | 6.8 | -0.01 |
| union (ignore time) | 75% | 12% | 88% | 4.5 | 0.60 | 0.41 | 8.3 | 8.5 | -0.22 |

  Each row arrives once in 8 seeds, at about 19 s (union 19.7 s). That is not a win under the keep rule (collisions near 20%, goal rate up): risk and adapt collide on half the seeds, discount and union on three quarters, and the last two overlap people (negative clearance). `sigma_scale` stays 1.0 on `RiskPlanner` so callers that omit it do not change; `compare` keeps passing 0.5. A 12% success here is still a 20 s timeout on a 10 m goal, not the 30–40 s learned-risk row above.
- **Live Nav2 rerun (Gazebo hospital, 10 peds, `max_speed:=0.5`, spawn offset 1.5/1.0, 120 s, `/tmp/social_nav_hospital_s0` and `_s1`):** collisions / min clearance m / path m. Seed 0: plain 4 / -0.45 / 29.0, cv 0 / 0.12 / 4.3, learned 3 / -0.41 / 9.4. Seed 1: plain 1 / -0.04 / 16.1, cv 4 / -0.08 / 16.9, learned 1 / -0.14 / 4.8. The first run (0.15 m/s, no offset) stays invalid. These two seeds do not rank the planners: cv seed 0 and learned seed 1 travelled only ~4 m in 120 s, so a low collision count there is a robot that barely moved.
- **Watchdog + online conformal:** unit tests pass (7); live-checked on a private ROS domain (fallback on stale tracks, recovery after clean ticks, degrade to CV on far-from-CV output).
- **Detector:** synthetic RGB-D through the Kalman tracker: <0.2 m position, <0.3 m/s velocity error, exactly 3 IDs for 3 walkers with 10% missed detections; the tracker swaps IDs when people cross (nearest-neighbour association).

---

**Conformal risk budget: why it lost, and the clipped version (2026-11-20).** Dumping the learned radii after full episodes confirmed the hypothesis: in crossing/crowd runs the 0.4 s radius collapses to the 0.05 m floor (nominal 0.4) while the 3.2 s radius grows to 2.6-7.6 m (nominal 1.7), because pedestrians bounce off arena walls, which a constant-velocity predictor cannot foresee. Fix in `social_nav_adversary.py`: the published radius is the learned radius floored at the fixed sigma schedule (conformal only inflates), capped at 1.5x it, and EMA-smoothed (0.1/cycle); the raw learned radii stay available as `raw_radii`. 15-seed benchmark (collision / intrusion s / jerk / success; random6 = 30 runs, adversarial6 = 30): crowd8 risk 0.00/0.1/1.39/0.73, old 0.13/0.8/2.08/0.47, clipped 0.00/0.2/1.85/0.40; adversarial6 risk 0.03/0.6/1.36/0.77, old 0.07/0.8/2.83/0.53, clipped 0.03/0.5/1.90/0.53. The clipped version removes the collision and intrusion regressions and cuts jerk by 10-30% versus the old one, but it still does NOT beat the fixed-sigma RiskPlanner: jerk is higher and success lower on most scenarios. Negative result: online conformal widening is not worth it on this simulator; the fixed schedule stays the recommended planner.

## Research notes (2026-11-18, web search; most sources are preprints, course projects or self-reported)

- **Stuck recovery.** KAIST mode-switching frontier search watches its own trajectory and, when progress stops, switches to a recovery mode that picks a target from a global database of remembered frontiers. Our forgive/relax steps are a simpler version; a real recovery mode that jumps to the best remembered frontier is the upgrade. An ASU ROS 2 course project uses a 3 m target lock (stops goal flip-flopping), a failure blacklist and a ~6 s stuck-in-turn abort.
- **Stop rules.** Practical systems stop at a coverage threshold (e.g. 97%) because completeness is hard to prove; report coverage against a ground-truth area, not "100%".
- **Metrics to add.** Explore-Bench and Faigl and Kulich define time to a coverage threshold, distance travelled, per-iteration compute latency. frontier_exploration_ros2's author reports 338.6 m to 263.7 m and 9:47 to 7:22 versus m_explore_ros2 (self-reported). We do not record distance travelled in `benchmark.py` yet.
- **Controller TF freeze.** Community causes: scan stamps zero or ahead of the ROS clock, message-filter queue-full drops, a slow odom to base transform. None matches our case (only controller_server's own buffer stalls); the `scan_to_odom_cloud` workaround stays the specific fix.
- **Multi-robot / CSLAM.** Swarm-SLAM merges pose graphs and loop closures, not occupancy grids, so comparing it with our merged 2D grids needs a poses-to-grid bridge first.
- **Mecanum / Ackermann.** Nav2 MPPI has `Omni` and `Ackermann` motion models (Ackermann has `min_turning_r`); Smac 2D suits only circular diff-drive/omni robots, so Ackermann needs Smac Hybrid-A*. No mecanum-specific tuning guidance found.
- **Social navigation.** 2026 work pairs online conformal calibration with runtime-certified planning (CoCoNav), conformalizes whole distance fields (FCP-MPC), or calibrates on how pedestrians react to the plan (interaction-aware CP); ETH/UCY is the shared benchmark. Fits our existing online gate.

## 48. Layered terrain costmap, borrowed from mesh_navigation (2026-11-25, updated 2026-11-26)
`scripts/ply_to_layered_costmap.py` takes a terrain `.ply` and writes graded Nav2 masks, instead of the single blocked/free test in `ply_to_traversability.py`. The idea of combining terrain cost layers comes from naturerobots/mesh_navigation. No code or dependency was taken: the layers are computed on a 2D height grid, so plain Nav2 can use them.
- **Layers:** steepness, roughness, step, ridge, border, clearance (low overhangs block, high canopy is ignored) and uncertainty (few points in a cell; a count-based stand-in inspired by ProTrav, arXiv 2610.30839, not a probabilistic model). Each is scaled to 0..1; the result is the weighted max plus an inflation halo.
- **Outputs:** `<out>_speed.yaml` (SpeedFilter), `<out>_keepout.yaml` (cells at or above `--lethal`), a PNG per layer, `_cost.png`, and `_why.png` (which layer dominated each cell).
- **Use:** `slam_nav.launch.py terrain_cost:=<ply>` builds the masks and fills any empty `gs_speed_mask` / `gs_keepout_mask`. The PLY must be in the spawn-relative map frame. In a headless `rough_terrain` launch the masks were built and Nav2 loaded them; driving with them has not been measured.
- **Per drive type:** `--drive-type diff|mecanum|ackermann` picks preset limits (untuned guesses); explicit `--max-*` flags override.
- **Mask encoding:** `map_server` in `scale` mode reads black as 100 and white as 0 (checked with a test PGM). `gs_speed_mask_from_splat.py`, `gen_terrain_speed_mask.py`, `heightmap_to_terrain.py` and the first version of this script wrote it inverted. All are fixed and cap below 100, because Nav2 treats a 0% limit as no limit.
- **Speed floor:** Humble DWB scales max speeds with a speed limit but not `min_speed_xy` / `min_speed_theta`, and rejects a sample under both. With max 0.15 / 0.4 and min 0.08 / 0.3, turning in place is lost below 75% and a 5% limit rejects every sample. The floor is now 80% in the terrain mask scripts (`gs_speed_mask_from_splat.py` still goes down to 5%). `nav2_doctor` reports this as `FILTER_BELOW_MIN_SPEED`.
- **Sim status:** one run with a 5% tile limit on `multi_terrain_robot_diff` stalled. A control run without any mask also aborted 4 of 6 goals, so that world has a separate, unexplained navigation problem. A later run with the 80% floor and `planner:=smac2d` reported an 80% limit in the tile zone, but goals timed out, probably because they sat behind a separator wall. Machine load reached about 50, so no driving result is reliable.
- **Offline results:** 16 unit tests pass (this script and `terrain_traversability`). `map_outdoor_rocks_3d.ply` comes out 30% lethal; it is a noisy scan, so treat that as noise.

## 49. Leaderless swarm formation in the decentral node (2026-11-26)

`controller:=decentral decentral_swarm:=line|wedge|diamond|column|circle` (node param `swarm`, `swarm_spacing` 1.5 m, `swarm_ramp` 2 m). Unlike the convoy in §43 there is no leader pose: every robot runs the same pure functions in `decentral_nav_node.py` on the robots it sees through TF.

- **Slots:** centroid of the visible robots plus heading toward the shared plan goal (latched within 1 m of the goal) give the group frame; `swarm_offsets` lays out centred slots, `swarm_slots` places them.
- **Assignment:** `assign_slots` minimises total travel (exhaustive up to 7 robots, greedy above). All robots get the same answer from the same data, and a previous assignment is kept unless the new one saves more than 0.5 m, so slots don't flip.
- **Following:** the robot's own Nav2 plan is shifted onto its slot offset by `shift_plan` (ramps from 0 at the robot to the full offset over `swarm_ramp` m), then goes through the normal VO/MPPI/ORCA avoidance, so slots stay a soft goal and avoidance stays the hard part.
- **Cohesion:** `cohesion_scale` slows a robot that is ahead of its slot along the travel direction (floor 25% of `v_max`).
- **Status line:** `swarm=<form> slot_err=<m>` is appended to the 2 s status log.
- **Limits:** assumes all robots get the same goal; if a neighbour drops out of TF the slots are recomputed for the remaining robots. Unit-tested only (4 tests, 33 pass in `test_decentral_nav_node.py`); not yet run in Gazebo.

**Update (same day): benchmark + fixes.** Tested with a ROS-free harness (N unicycles on the node's own functions, ORCA, open floor, 14 m run, 3/5/8/12 robots, wedge/line/circle/diamond; not Gazebo).
- **Bug fixed:** the first version added the slot offset on top of the robot's own lateral position, so formations flew apart (lateral spread ±12 m). `shift_plan` now starts the path AT the slot (`start = slot - robot`) and blends to the goal offset over `swarm_ramp` (6 m).
- **Smoothness:** heading and slot offset are low-passed (`swarm_smooth` 0.2), `cohesion_scale` is a smoothstep. Command jerk drops ~15-45% for 5+ robots (12 robots: 0.73 -> 0.33-0.41).
- **Cohesion:** the group slows to its worst slot error (every robot computes everyone's error from the shared slots), `swarm_cruise` 0.8 leaves headroom for laggards. This was the only clear win: 12 robots final slot error 2.5-4.6 m -> 1.2-1.5 m. Cruise and smoothing gain barely mattered (swept 0.8/0.9, 0.2/0.4).
- **Squeeze (new):** the formation shrinks toward 0.5x spacing when the nearest scan point is closer than 2.5 m (tighten fast, relax slowly). Each robot uses its own clearance, so slots can differ slightly between robots in clutter. Unit-tested only.
- **Open (SUPERSEDED, see 'Root cause found' below):** with 8+ robots none of the configs (baseline included) settle inside 90 s: ~1 m slot error remains and ORCA crowds at the goal. 3-5 robots settle in 35-48 s (slower than baseline by the 0.8 cruise).
- **Tried and reverted:** slowing the group only for robots that lag along the travel direction (instead of the worst total slot error). Worse for lines of 8-12 robots (jerk 0.63-0.69 vs 0.33, final error 2.5 m vs 1.2 m), so the total-error rule stays.
- **Also tried, no gain:** (a) treating robots parked at their slot goal as static obstacles in the harness (identical results: nothing arrives in 90 s, so it never triggers); (b) group slowdown on the 75th/50th percentile of slot errors instead of the worst (`SwarmState(group_q=...)`, default 1.0 = worst): mixed, jerk worse on lines. The 8+ robot stall is controller-independent (vo, mppi_prior and orca all fail the same way); in the trace 2-3 robots end up far from their slots (error 3-5 m) and stall nose to nose, throttling the group. Likely a slot-assignment / initial crossing problem, not goal crowding. Still open. (SUPERSEDED, see 'Root cause found' below.)
- **Assignment now Hungarian** (`scipy.optimize.linear_sum_assignment`): the old code fell back to a greedy match above 7 robots, which can cross paths. Optimal matching improved mean slot error a little at 8 robots (wedge 1.40 -> 0.96, circle 12: 1.66 -> 1.05) but the 8+ robot runs still don't settle in 90 s, so crossings were not the main cause. A stall-triggered pairwise slot swap (aclswarm / Wang-Rubenstein idea) is untried.

**Matplotlib simulations (2026-11-26).** `scripts/gen_swarm_formation_viz.py OUT` regenerates everything in `images/swarm_formation/` from the node's own `SwarmState` / `compute_velocity` (ROS-free; no Gazebo). Files: `anim_run.gif`, `anim_morph.gif`, `anim_squeeze.gif`, `anim_stall8.gif`, `base_vs_new.png`, `cohesion_time.png`, `smoothness.png`, `scaling.png`, `assignment.png`, `leader_vs_leaderless.png`, `robustness.png`. What they showed:
- **Scaling:** 3 and 5 robots settle 100% (4 formations x 2 seeds). 8 robots: 12% (base) / 25% (new). 12 robots: 12% / 12%. The improved config lowers final slot error at 12 robots (2.07 -> 1.65 m) and jerk, but is not faster: at 12 robots base reaches the goal line (mean x 14.1) while new only reaches 12.7 (cruise 0.8 + group slowdown). Smoother and more cohesive, not quicker.
- **Assignment:** on 12 random robots the old greedy match had 13 crossing robot->slot segments (81.6 m total), Hungarian has 0 (72.4 m). In the 8-robot stall run there were 0 crossings at mid-run, so crossings are NOT what stalls it.
- **Leaderless vs leader-based:** remove robot 1 at 25 s. Leader-based followers hold at x=10.2 m forever; leaderless survivors keep going and reach x=14.0 at ~51 s.
- **Robustness (6 robots, wedge):** neighbour position noise up to 0.3 m, 1 s observation delay and 1-2 dropouts do not change the final slot error (~0.95 m clean) and the min robot gap after 10 s stays above 0.69 m (contact 0.6).
- **Squeeze (re-tested after fix):** the first squeeze scene was wrong: the harness plan ran straight through the wall, so robots clipped it with or without squeeze (0.03 m). With plans routed through the gap like a Nav2 plan, a wedge of 4 clears the wall by 0.46 m without squeeze and 0.73 m with it (robot radius 0.30), settling in 44 s vs 42 s. New `shift_plan_clear` also folds the slot offsets toward the plan when a scan point is within 0.55 m of the shifted path in the next 6 m (soft slot, hard wall); `SwarmState.fold` exposes the scale. Squeeze clearance is each robot's own, so slots can differ slightly in clutter.

**Dynamic leader mode (2026-11-26, `decentral_swarm_leader:=true`, node param `swarm_leader`).** `elect_leader` picks the robot closest to the group goal from shared data (same answer on every robot, no messages; incumbent keeps the role unless another is 1 m closer; a robot that drops out of TF is replaced at once). Slots anchor on the leader (it always holds slot 0 and its plan ends exactly at the goal) instead of the centroid; status line shows `leader=<name>`. Sim, 5 robots, 2 seeds: wedge, clean: leaderless settles in 42-44 s, jerk 0.53; dynamic leader does not settle in 90 s (mean x 13.1), jerk 0.28 (smoother, slower). Wedge with the front robot killed at 25 s: leaderless 40-42 s, dynamic leader 63 s / not settled. Line: dynamic leader is bad (final slot error 3.7 m vs 0.8 m) because slot 0 is the end of the line and the whole line hangs off one side of the goal. So: leaderless virtual structure stays the default; leader mode only suits formations whose slot 0 is a tip (wedge, diamond, column). Unit-tested (40 pass); not yet run in Gazebo.

**Root cause found (2026-11-26, found from the Gazebo run's final shape): `shift_plan` ramped the slot offset in over `swarm_ramp` = 6 m of PLAN LENGTH.** As a robot neared the goal its plan got shorter than 6 m, so the plan's end received only `length/6` of the offset: targets slid back onto the group goal and the formation collapsed into a tight diagonal line (sim: constant ~0.8 m slot error, plan ends 0.9 m apart; Gazebo: 5 robots, mean slot error 1.09 m). Fix: the ramp is capped at the plan length, so the plan always ends at the FULL offset (+1 test). Effect, sim, open floor, 4 formations x 2 seeds, 90 s: final slot error ~0.01 m (was 0.8) for 3, 5 and 8 robots; **8 robots now settle 100%** (was 12-25%). This was the "8+ robot stall": the earlier conclusions that it was controller-independent, not crossings and not goal crowding were right, but the bug sat in the formation code, not the controller. Also fixed on the way: heading now freezes 4 m from the goal (`freeze_d`, was 1 m), the sim's "settled" test uses the group's mean x (the rearmost robot of a wedge never reaches the line), and the scan points of tracked neighbours/people are dropped before squeeze/fold (`drop_known_bodies`).
- **12 robots:** base config settles in 47 s (slot error ~1 m), the smoothing+cohesion config was slower (75-94 s, 75% settle) because the group slowdown throttles everyone while the 12-robot shape reconfigures. Defaults changed to `swarm_cruise` 1.0 (no headroom loss) and `group_tol` 1.5 m (was 0.8): 88% settle in 74 s, jerk 0.38 vs 0.41. Smoother, still slower than the base at 12 robots. The numbers in the 'Matplotlib simulations' bullets above that mention 8+ robots not settling, the old scaling curve and `base_vs_new` predate this fix; the PNGs are regenerated.

**Asset review (2026-11-26).** README shows 3: `decentral_gz/swarm_5_wedge.gif` (Gazebo, 5 robots), `swarm_formation/anim_run.gif` (sim) and `leader_vs_leaderless.png` (the clearest claim). Kept in `images/swarm_formation/` but not in the README: `anim_morph.gif`, `anim_squeeze.gif`, `assignment.png`, `scaling.png`, `robustness.png`, `cohesion_time.png`. Removed: `smoothness.png` (base and improved lines identical after the fix), `base_vs_new.png` (no difference for N<=8, clipped title), `anim_stall8.gif` (the stall was the plan-length bug, nothing left to show). Open: in `cohesion_time.png` the 12-robot worst slot error climbs to ~14 m, so at 12 robots some robots are left far behind. The 5.8 MB `decentral_gz/swarm_5_wedge.mp4` is not linked from the README.

**Second formation bug: straggler humps (2026-11-26).** At 12 robots one robot kept driving AWAY from its slot (slot error grew to 14 m, robot left the arena at y=20). Cause: the plan fed to the controller was `plan + start*(1-f) + off*f` with `start = slot - robot`. For a robot far from its slot the original plan (robot -> goal) already carries that lateral gap, so adding the offsets on top produced a hump (reconstructed: path rose from y 7.5 to 12.9, then back to 7.0 at the end) and the robot followed it outward. Fix: the path now starts AT the robot and ends at goal + slot offset, blended over the whole plan (`swarm_ramp` 0 = whole plan; `f = s/L`). For a robot already in its slot that is a straight line in the group heading (rigid translation); for a displaced robot it is a straight line back into the shape. Sim (open floor, 4 formations x 2 seeds, 90 s): 5 robots 100% settle in 32 s, 8 robots 100% in 39 s, **12 robots 100% in 61 s (was 75%, 74-94 s)**, final slot error 0.01-0.02 m everywhere (12 robots was 1.07 m), jerk 0.31-0.35 (was 0.39-0.45), worst transient error 1.8 / 3.9 / 6.8 m for 5 / 8 / 12 robots (was ~14 m). The earlier 'Root cause found' numbers and the PNG/GIF assets predate this fix and are being regenerated.

**Final sim numbers after both fixes (regenerated assets, open floor, 4 formations x 2 seeds, 90 s).** Every N in 3/5/8/12 settles 100% with final slot error 0.01-0.02 m, for both the base config and the shipped one. The shipped config (smoothing + group slowdown) is smoother at 8-12 robots (jerk 0.32 / 0.31 vs 0.35 / 0.34) but slower at 12 (about 50 s vs 37 s to settle, `cohesion_time.png`), so it trades speed for smoothness only for big groups; for 3-5 robots the two are identical. Squeeze through the 3.4 m gap: closest wall point 0.90 m (robot radius 0.30). Robustness (6 robots): final error 0.01 m clean, 0.05 / 0.15 m with 0.1 / 0.3 m neighbour noise, 0.02 / 0.13 m with 0.3 / 1 s delay, 0.02 / 0.08 m with 1 / 2 dropouts; closest gap 0.80 m or more. The Gazebo GIF (`decentral_gz/swarm_5_wedge.gif`, slot error 0.59 m, machine under load 80+) predates the second fix; a clean re-record is pending until the machine is quiet (load < 8, no other gz/ros2 launch, MemAvailable > 3000 MB).

## 50. Crossing / head-on obstacle scenario (2026-11-29)

`scripts/benchmark_crossing.sh [dwb|dwbfp|cv|mppi]` drives a 5 m Nav2 goal in `empty_room` while one round mover
crosses the path or walks at the robot, one fresh headless sim per trial. The mover's start, side, speed and timing
come from the seed (`crossing_core.py`). Success means the goal was reached in time with no contact that began while
the robot was being commanded to move (`/cmd_vel_safe`; a pushed robot is not driving; touches under 1 s apart are one
contact). The table also counts any contact, trials with no interaction (gap never under 1 m), clearance from the
footprint and time spent standing still, and each result records how far the true final pose is from the goal (Nav2 can
report success short of it). Both poses are Gazebo truth. The mover ignores the robot, so stopping alone cannot pass a
head-on trial.

Arms: `dwb` is the default launch (with the custom `collision_monitor.py`); `dwbfp` adds `dwb_footprint:=true`, which
makes DWB score the whole footprint (`ObstacleFootprint`) instead of the centre cell; `cv` adds the constant-velocity
keepout mask; `mppi` and `rpp` (added 2026-12-26, not yet run) switch the controller. The Nav2 collision monitor arm is not wired.

**Results (reports/crossing_v2_rescored_result1.json, rescored 2026-12-24; per-arm scoring and caveats in `docs/CONTROLLER_RESULTS_SURVEY.md`).**
On `crossing`, the `cv` arm (DWB plus the constant-velocity keepout) beats plain `dwb`: `cv` passed 9 of 11 valid
trials against 1 of 14 for `dwb`, and on the seeds both ran, 7 seeds were passed only by `cv` and none only by `dwb`
(exact one-sided p about 0.008, computed by hand, not by the gate). `dwbfp` (footprint check) was 2 of 15, no better
than `dwb`. **`head_on` is unsolved by every arm**: 0 of 12 to 15 for `dwb`, `dwbfp` and `cv`, and 0 of 2 for `mppi`.
Caveats: one world (`empty_room`) and one mover speed (0.3 m/s); 15 seeds at most per arm, `cv` has only 12 of them;
`mppi` has 5 trials in total (crossing 3 of 3, head-on 0 of 2), too few to compare; there is no RPP arm. The scoring
rule used afterwards was written after the counts were known, so the verdicts are descriptive.

`scripts/tool_checks.sh` records `nav2_doctor` (and optionally `percept_doctor`) beside each trial from local
checkouts; `TOOLS=0` turns it off. It never changes a score. Both tools stay silent until `/clock` publishes.

`scripts/scenario_schema.py` validates the shared scenario (`scenarios/*.yaml`) and result formats and converts crossing
results to them. The drivers do not read the YAML files yet.

**Synthetic avoidance study** (`scripts/ttc_critic.py`, no simulator): a time-to-collision cost and a velocity-shadow
cost in a small sampling controller, one mover, 10 seeds x 2 trial kinds. Moving contacts / mean time to goal: no
avoidance 13 / 29.6 s, stop-and-wait 0 / 22.4 s, velocity obstacle 0 / 23.8 s, time-to-collision cost 0 / about 40 s,
shadow cost 2-5 / about 39 s. Neither cost beats stop-and-wait here. Several movers and narrow spaces are untested, and
this says nothing about real Nav2 MPPI.

`ttc_cost` shape: zero when every rollout step stays `SAFE_GAP` clear of every track; otherwise `weight * (urgency^2 + 2*depth + dwell)`, plus `4*weight` for any real overlap (gap < 0). `urgency` is how early the first violation comes (1 at step 0, 0 at the horizon). `depth` is the worst penetration into the safe gap (the minimum gap over the rollout), normalised and capped at contact. `dwell` is the time-averaged penetration over the rollout, so leaving the gap quickly costs less than staying in it. The depth and dwell terms keep samples that all violate at step 0 distinguishable, so braking or opening the gap beats driving on.

## Appendix: moved from the README

Longer how-to text that used to live in the README.

### 3D cloud viewing and map completeness

View it live: add a PointCloud2 display on `/cloud_map` in RViz (RViz cannot save it). Save and open it afterwards:
`rtabmap_db:=my.db` on launch, then `rtabmap-export --cloud --voxel 0.02 --output my my.db` and open `my_cloud.ply` in MeshLab or CloudCompare.

Is the map complete? In RViz the 2D `/map` shows unknown cells in grey (grey inside the walls = not mapped yet). For 3D, `cloud_score/` colours the true surface by distance to your map, so red is what is still missing:
`python3 -m cloud_score my_cloud.ply truth.ply --align --plot-missing missing.png --plot errors.png`
(`--plot` shows the opposite, map points far from the true surface). `python3 -m cloud_score.mesh my_cloud.ply my.stl` makes a mesh, and `python3 -m cloud_score.mesh_marker /abs/my.stl` shows it in RViz as a Marker on `/mesh_marker`.

**Measured so far (2026-12-23).** `slam_score.py` on a real maze bag (`slam3d_fix`): walls within 10 cm 100%, mean 3.6 cm, 0 ghost cells, 48.3 m travelled, PASS; run it with `/usr/bin/python3` (a venv `python3` cannot import `rosbag2_py`). `cloud_score` on `map_outdoor_rocks_3d.ply` against a truth from `cloud_score/examples/rocks_truth.py` (bowl terrain + world props, spawn-shifted): accuracy 7.9% within 0.1 m, completeness 21.8%, p95 0.92 m, z offset -0.77 m. One drifting scan on a hilly bowl, so this is a baseline; a flat-world rescore needs a 3D cloud plus a box-only truth, and none exists yet.

### 15. Gaussian Splatting capture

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

#### A — Capture

```bash
# Gazebo (headless) + the teleportable capture rig, no robot/nav stack
ros2 launch rosnav_bot gs_capture.launch.py world_name:=cafe

# Sweep the waypoint grid, write nerfstudio-format data
ros2 run rosnav_bot gs_capture.py --ros-args \
  -p world_name:=cafe -p out_dir:=/home/asimov/gs_data/cafe
```

#### B — Train + view (separate nerfstudio venv)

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

#### C — Or view in RViz instead (Gaussian centers as a colored point cloud)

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

### 16. AI training (YOLO · Gaussian Splat keepout · RL)

Three research pipelines that plug into the existing stack. Core SLAM/Nav2 stay classical.

#### A — YOLO fine-tune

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

#### B — Gaussian Splat → Nav2 keepout

```bash
# full capture → ns-train → mask (needs nerfstudio venv)
bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe

# or mask-only from an existing points.npz
MASK_ONLY=1 NPZ=$HOME/gs_data/cafe_points_final.npz \
  bash src/rosnav_bot/scripts/gs_train_keepout.sh cafe

ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe \
  gs_keepout_mask:=src/rosnav_bot/maps/gs_keepout_cafe_final.yaml
```

#### C — RL local planner (PPO)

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

## Camera navigation tools: trackability, click-to-goal, GUI (2026-12-25)
Offline-built and unit-tested; none of it has run in a sim yet.
- **Trackability map** (`scripts/trackability_core.py`, `trackability_map.py`, `trackability:=true`): a world grid of where the camera kept or lost visual features, painted from `/track_quality` (1 OK, 0.5 WEAK, 0 LOST, published by `feature_track_viz.py`). Publishes `/trackability` (RViz, 0 tracked .. 100 lost) and `/trackability_speed_limit`. `frontier_coordinator.py` can penalise frontiers there with `trackability_weight` (default 0 = off). Another session's `camera_explore.py` keeps a heading-aware version for `frontier_explorer.py`; both are opt-in, the sim decides. Related work found: perception-aware UAV exploration; no Nav2 layer doing this was found, novelty not proven.
- **Click-to-goal** (`scripts/click_to_goal.py`, `click_goal:=true`): a click in the camera image (rqt_image_view "publish mouse click") plus the depth under it becomes a goal 0.5 m short of the point, snapped to a free cell of the global costmap.
- **Visual Nav GUI** (`scripts/visual_nav_gui.py`; `--demo` needs no ROS): camera and map panels, both click-to-go, tracking/speed/pose chips, Cancel. RViz: `rviz/visual_nav.rviz`.
- **Camera Nav2 params** (`apply_camera_scan_mode`, with `scan_source:=camera`): local window 8 m, scan raytrace capped at 3 m.
- **Scoring a camera run**: `slam_score --ate` (bag path checked on a real maze bag: ATE 0.002 m aligned, 1.8 m unaligned = spawn offset, not drift), `nav_explore_eval` signed `wall_offset_mean_m`, and `scripts/track_quality_report.py BAG` for tracked % and lost events.
