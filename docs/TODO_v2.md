# TODO v2

Date: 2026-11-26. Merged from two drafts (rosnav-1d and rosnav-51). `docs/TODO.md` is the older, detailed list and is untouched. Nothing here is committed.

Session 2026-12-10: no sim. Load was 9.5, MemAvailable 2.7 GB, disk 8.2 GB free. The rules are load under 8, memory over 3 GB, disk over 15 GB. Offline items below that do not need a sim were done. Nothing was committed or pushed.
Value / cost: H = high, M = medium, L = low. "Sim" means it needs a quiet machine: load under 8, MemAvailable over 3000 MB, disk over 15 GB, one sim at a time, private `ROS_DOMAIN_ID`.

Master list is `TODO_LIST.md` (status 2026-12-18). In the table below, Sim = yes means **heavy** (sim or GPU, quiet machine, one at a time); Sim = no or confirm only is **light**. Duplicates: item 2 (TF freeze) is also `TODO.md` "Most promising next" 1; the execution-aware penalty is in "Top five" 4 and in the 2026-12-05 list (one task); item 13 is also the commit items in `TODO.md`.

## Ranked

| # | Item | Value | Cost | Sim | Notes |
|---|---|---|---|---|---|
| 1 | `speed_limit_topic` on `controller_server` (confirmed bug) | M | L | no | `controller_server` never listened on `/gs/speed_limit`: `libcontroller_server_core.so` declares `speed_limit_topic` with default `speed_limit`, and only the costmap SpeedFilter plugins set `/gs/speed_limit`. Fix applied 2026-11-26 as one line under `controller_server.ros__parameters` in the 11 nav2 params files that have the filter. Uncommitted, not yet seen in a sim. Check with `ros2 topic info /gs/speed_limit -v` while a speed mask is active. Found by rosnav-51. |
| 2 | Root-cause the TF freeze ("Transform data too old"), single sim first | H | M | yes | Blocks house, RTAB-Map + RPP and long hospital runs. Upstream links it to Humble Fast DDS regressions, with Cyclone DDS as the usual workaround; ours still froze on RTAB-Map with Cyclone. Test the other leads: `map→odom` rate and stamp (`ros2 topic hz /tf`), `BRIDGE_SPLIT=1`, 640x480 cameras. Then settle one config and document it. |
| 3 | Headless launch on a private domain, then `nav2_doctor` | H | L | yes | The 2026-11-26 audit was static only; this is the one check never done: `multi_robot.launch.py explore:=false headless:=true`. Also pick one `nav2_doctor` source of truth: `~/nav2_doctor` (standalone repo) vs `src/rosnav_bot/scripts/nav2_doctor.py` vs the stale build copy in `install/`. Add a sim-free regression test for it. |
| 4 | Guard against fake NavigateToPose success | M | L | confirm only | DONE (checked 2026-11-26): the guard already exists in `frontier_explorer.py`, `frontier_coordinator.py` and `benchmark.py`, with tests. A sim confirmation is still open. Original: Seen in RTAB-Map runs: "Reached the goal!" 0.1 s after accepting a goal 9 m away, then the explorer resends the same goal forever. Do not count a goal reached unless the robot moved. Small explorer change, offline-testable, confirm in a sim. |
| 5 | Regression suite with pass/fail thresholds | H | M | yes | Fixed matrix (world x controller x seed) with thresholds on bbox_fill, wall error and no frozen run, using the overnight scheduler. Add a kinematic no-Gazebo smoke tier that can run in CI. |
| 6 | KISS-ICP corridor at 0.5 m/s | H | L | yes | `PATTERN=weave RKO=0 LIOSAM=0 src/rosnav_bot/scripts/benchmark_kiss_icp.sh corridor` (refuses above load 8). GenZ-ICP only if error grows while yaw stays smooth (item 11). |
| 7 | Social nav sigma default | H | L | no | DECIDED 2026-12-10: `RiskPlanner.sigma_scale` stays 1.0 so callers that omit it do not change. `compare`, `eval_social_ppo.py` and `replay_ab.py` keep passing 0.5. Rerun of `compare` (8 seeds, 24 people, 20 s): risk 0.50/0.12, discount 0.75/0.12, adapt 0.50/0.12, union 0.75/0.12 (collision/success). None keeps collisions near 20%. Tables in concepts.md §47.3 and `docs/TODO.md` updated. |
| 8 | Short-horizon (2.0 s) flag for RiskPlanner | L | L | no | Dropped: at 24 peds the oracle shows no tuning avoids overlap. |
| 9 | Stop explore auto-save overwriting `maps/map_<world>` | M | L | no | DONE 2026-11-26 (uncommitted): `multi_robot.launch.py` and `slam_nav.launch.py` both use `_common.default_map_save_prefix` (`~/.ros/rosnav_maps/map_<world>`). `explore:=false` still loads `maps/map_<world>`, so a new map has to be copied there. |
| 10 | Overnight queue report review | M | H (time) | no | REVIEWED 2026-11-26: results and the bugs already fixed are in concepts.md §40 (2026-10-13/14). No run logs found for the 0-cell cases checked (e.g. `ob_map_office` keeps only maps), so office / empty_room / cluttered-room 0 cells, corridor stall and mecanum/ackermann + RPP coverage need new sim runs. |
| 11 | GenZ-ICP corridor run, only if item 6 shows drift | M | M | yes | Read the GitHub "Other" license file before copying anything. |
| 12 | Add Francis / SocNavBench-style metrics to `nav_explore_eval` | M | M | no | Already in the social-nav compare table. |
| 13 | Commit hygiene: land the ~127 uncommitted paths in small scoped commits | M | M | no | User's call; stage only your own hunks; one-line messages, squash. |
| 14 | Wire or delete unwired nodes | L | M | confirm | DONE in launch, off by default, not yet seen in a sim. `pointcloud_filter` was already `cloud_filter:=true`. `door_zones:=true` starts `door_zone_manager.py` (hold + 0.001 m/s cap, coordinator skips that robot). `cbf:=true` inserts `cbf_safety_filter.py` after the velocity smoother. `lane_keep:=true` and `adas:=true` insert those nodes on the single-robot cmd_vel chain. All four scripts are installed. |
| 15 | Glass run, RKO-LIO, GlassGuard | L | M | yes | Defer per `docs/TODO.md`. |
| 16 | Outdoor / GPS: RTAB ground-as-obstacle tuning, dual-EKF wiring | L | H | yes | Large, low reuse. Defer. |

## Top five to do first (all need a quiet machine)
1. TF freeze root cause.
2. KISS-ICP corridor at 0.5 m/s.
3. Headless launch on a private domain, then `nav2_doctor`.
4. Execution-aware frontier penalty (2 robots, 5 seeds). The accept bar is failed goals down at least 30% and coverage not down more than 5%.
5. One sim confirm for the launch flags added 2026-12-10: `door_zones`, `cbf`, `adas`, `lane_keep`, and that `controller_server` is subscribed to `/gs/speed_limit`.

## Next concrete steps (2026-12-18; order = by value and cost)
1. [heavy] TF freeze root cause, single sim first (item 2).
2. [heavy] KISS-ICP corridor at 0.5 m/s (item 6).
3. [heavy] Headless launch on a private domain, then `nav2_doctor` (item 3).
4. [heavy] Execution-aware frontier penalty, 2 robots x 5 seeds (accept: failed goals down at least 30%, coverage not down more than 5%).
5. [heavy] One sim confirm of the 2026-12-10 launch flags (`door_zones`, `cbf`, `adas`, `lane_keep`, `/gs/speed_limit`).
6. [light] Port `--steep` / `--hdiff` into the rosnav `mesh_route.py` (see `TODO_LIST.md` section F).
7. [heavy] Mesh planner on a case where the straight line fails (`TODO_LIST.md` section F, 2).

## Sources
- https://discourse.openrobotics.org/t/nav2-issues-with-humble-binaries-due-to-fast-dds-rmw-regression/26128/2
- https://github.com/ros-planning/navigation2/issues/4111
- https://docs.ros.org/en/iron/p/nav2_system_tests
- https://index.ros.org/p/prox_mpc_benchmark/
- https://cps-test-lab.github.io/robovast/
- Social nav papers and repos are cited in `docs/TODO.md` (PGIF-MPPI arXiv:2608.08323, DUCCT-MPPI arXiv:2605.28330, GenZ-ICP arXiv:2411.06766).

## Added 2026-12-05 (proposals only; each needs a go)
- [x] Path-cost (grid A*) frontier allocation, 2026-12-10. `bench_frontier_allocation.py --path-cost`, seeds 0-499, cafe + maze, same Hungarian assignment, true length = 4-connected path. Cafe +2.16% (500/500), maze +4.92% (498/500; 2 seeds sat in disconnected free space). Gate was 3% on both maps, so it does not clear. The coordinator already scores with that grid distance and uses it to drop unreachable goals; this run does not change that.
- [ ] Execution-aware penalty in frontier_coordinator.py: 2 robots, 5 seeds per arm. Fails if failed goals are not down >=30% or coverage drops >5%. 2-3 h gated sim.
- Papers: 2604.03042 is DP-GMM frontier prioritisation for multi-drone exploration (not comms blackouts); 2603.07973 VORL-EXPLORE is grid-world, compares greedy/Hungarian/auction; 2611.20558 is a single sim run, not useful.
- [ ] Rerun visual SLAM to confirm the 0/3 is the test bug (cafe spawn yaw -1.57 not rotated).
  - 2026-12-23 code read (no sim): `scripts/map_accuracy_eval.py` has only `--world/--map/--ignore-tilted/--min-top`; it never applies the spawn pose, so it compares a saved map (SLAM frame = robot start frame) with world coordinates. That only lines up when the spawn is the origin with yaw 0. Cafe spawns at (0.0, -2.0) yaw -1.57 (`slam_nav.launch.py` spawn table), so a correct vslam map would score near zero: a plausible cause of 0/3, not confirmed. `world_to_map.py` already has `to_start_frame(pose, spawn)`, and `slam_score.py` uses it (that path is fine). `slam_accuracy_monitor.py` self-aligns yaw on its first sample, so the live error numbers are not affected. I found no log or report that records the original 0/3 run, so which scorer produced it is unknown.
  - Rerun would need (gated, ~15 GB disk, >3 GB RAM, load < 8, own ROS_DOMAIN_ID): `world_name:=cafe slam_algo:=vslam` for 3 variants, same seed, save each map, then score twice: `map_accuracy_eval.py` as-is (expect ~0) and after adding a `--spawn X Y YAW` option that moves the world collisions into the start frame via `world_to_map.to_start_frame` (expect a normal score). If both stay ~0 the maps themselves are bad. Also run `slam_score.py` on a recorded bag as a cross-check. DONE 2026-12-23: `map_accuracy_eval.py --spawn X Y YAW` added (world shapes moved into the start frame), 2 new tests, 9 pass in that file; not run on a real vslam map.
