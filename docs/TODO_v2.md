# TODO v2

Date: 2026-11-26. Merged from two drafts (rosnav-1d and rosnav-51). `docs/TODO.md` is the older, detailed list and is untouched. Nothing here is committed.
Value / cost: H = high, M = medium, L = low. "Sim" means it needs a quiet machine: load under 8, MemAvailable over 3000 MB, disk over 15 GB, one sim at a time, private `ROS_DOMAIN_ID`.

## Ranked

| # | Item | Value | Cost | Sim | Notes |
|---|---|---|---|---|---|
| 1 | `speed_limit_topic` on `controller_server` (confirmed bug) | M | L | no | `controller_server` never listened on `/gs/speed_limit`: `libcontroller_server_core.so` declares `speed_limit_topic` with default `speed_limit`, and only the costmap SpeedFilter plugins set `/gs/speed_limit`. Fix applied 2026-11-26 as one line under `controller_server.ros__parameters` in the 11 nav2 params files that have the filter. Uncommitted, not yet seen in a sim. Check with `ros2 topic info /gs/speed_limit -v` while a speed mask is active. Found by rosnav-51. |
| 2 | Root-cause the TF freeze ("Transform data too old"), single sim first | H | M | yes | Blocks house, RTAB-Map + RPP and long hospital runs. Upstream links it to Humble Fast DDS regressions, with Cyclone DDS as the usual workaround; ours still froze on RTAB-Map with Cyclone. Test the other leads: `map→odom` rate and stamp (`ros2 topic hz /tf`), `BRIDGE_SPLIT=1`, 640x480 cameras. Then settle one config and document it. |
| 3 | Headless launch on a private domain, then `nav2_doctor` | H | L | yes | The 2026-11-26 audit was static only; this is the one check never done: `multi_robot.launch.py explore:=false headless:=true`. Also pick one `nav2_doctor` source of truth: `~/nav2_doctor` (standalone repo) vs `src/rosnav_bot/scripts/nav2_doctor.py` vs the stale build copy in `install/`. Add a sim-free regression test for it. |
| 4 | Guard against fake NavigateToPose success | M | L | confirm only | DONE (checked 2026-11-26): the guard already exists in `frontier_explorer.py`, `frontier_coordinator.py` and `benchmark.py`, with tests. A sim confirmation is still open. Original: Seen in RTAB-Map runs: "Reached the goal!" 0.1 s after accepting a goal 9 m away, then the explorer resends the same goal forever. Do not count a goal reached unless the robot moved. Small explorer change, offline-testable, confirm in a sim. |
| 5 | Regression suite with pass/fail thresholds | H | M | yes | Fixed matrix (world x controller x seed) with thresholds on bbox_fill, wall error and no frozen run, using the overnight scheduler. Add a kinematic no-Gazebo smoke tier that can run in CI. |
| 6 | KISS-ICP corridor at 0.5 m/s | H | L | yes | `PATTERN=weave RKO=0 LIOSAM=0 src/rosnav_bot/scripts/benchmark_kiss_icp.sh corridor` (refuses above load 8). GenZ-ICP only if error grows while yaw stays smooth (item 11). |
| 7 | Social nav: `sigma_scale` fix landed (uncommitted); decide the default and refresh stale numbers | H | L | no | Found by rosnav-51: `sigma_scale` was ignored in `RiskPlanner.plan` unless `conformal_radii` was given, so every earlier sigma row (incl. the "underconfident prediction" row in `docs/TODO.md`) tested nothing. Fixed at `social_nav_core.py:305` (`sigma = sscale * (0.10 + 0.22*t)`) plus one test; default `sigma_scale` 1.0 leaves unscaled callers unchanged, but `compare`/`risk_variants`, `eval_social_ppo.py:57` and `replay_ab.py:172` pass 0.5 and now behave differently. Results (16 seeds, 20 s, coll/succ): 8 peds sigma 1.0 0.00/0.62 -> sigma 0.5 0.00/0.94 (oracle 0.12/0.94); 12 peds 0.06/0.25 -> 0.12/0.69 (oracle 0.38/0.75), clearance 0.37 m. 24 peds, `compare` (8 seeds): risk 0.00/0.00 -> 0.50/0.12, so 24 peds stays a stress row (oracle there 0.62/0.19). To do: decide the default sigma (0.5 trades collisions for success at 12+ peds), rerun `compare` and replace the stale numbers in `docs/TODO.md` and concepts.md, then a 12/16/24 density sweep for the README. Fewer samples (K=1) also helps at 8 peds with the old sigma, but not once sigma is scaled. |
| 8 | Short-horizon (2.0 s) flag for RiskPlanner | L | L | no | Dropped: at 24 peds the oracle shows no tuning avoids overlap. |
| 9 | Stop explore auto-save overwriting `maps/map_<world>` | M | L | no | DONE 2026-11-26 (uncommitted): `multi_robot.launch.py` and `slam_nav.launch.py` both use `_common.default_map_save_prefix` (`~/.ros/rosnav_maps/map_<world>`). `explore:=false` still loads `maps/map_<world>`, so a new map has to be copied there. |
| 10 | Overnight queue report review | M | H (time) | no | REVIEWED 2026-11-26: results and the bugs already fixed are in concepts.md §40 (2026-10-13/14). No run logs found for the 0-cell cases checked (e.g. `ob_map_office` keeps only maps), so office / empty_room / cluttered-room 0 cells, corridor stall and mecanum/ackermann + RPP coverage need new sim runs. |
| 11 | GenZ-ICP corridor run, only if item 6 shows drift | M | M | yes | Read the GitHub "Other" license file before copying anything. |
| 12 | Add Francis / SocNavBench-style metrics to `nav_explore_eval` | M | M | no | Already in the social-nav compare table. |
| 13 | Commit hygiene: land the ~127 uncommitted paths in small scoped commits | M | M | no | User's call; stage only your own hunks; one-line messages, squash. |
| 14 | Wire or delete unwired nodes | L | M | yes | `door_zone_manager`, `cbf_safety_filter`, `adas_acc`, `pointcloud_filter`. |
| 15 | Glass run, RKO-LIO, GlassGuard | L | M | yes | Defer per `docs/TODO.md`. |
| 16 | Outdoor / GPS: RTAB ground-as-obstacle tuning, dual-EKF wiring | L | H | yes | Large, low reuse. Defer. |

## Top five to do first
1. `speed_limit_topic` fix (done, needs a sim to confirm).
2. TF freeze root cause.
3. Headless launch + `nav2_doctor`.
4. NavigateToPose false-success guard. (done, needs a sim to confirm).
5. KISS-ICP corridor run.

## Sources
- https://discourse.openrobotics.org/t/nav2-issues-with-humble-binaries-due-to-fast-dds-rmw-regression/26128/2
- https://github.com/ros-planning/navigation2/issues/4111
- https://docs.ros.org/en/iron/p/nav2_system_tests
- https://index.ros.org/p/prox_mpc_benchmark/
- https://cps-test-lab.github.io/robovast/
- Social nav papers and repos are cited in `docs/TODO.md` (PGIF-MPPI arXiv:2608.08323, DUCCT-MPPI arXiv:2605.28330, GenZ-ICP arXiv:2411.06766).

## Added 2026-12-05 (proposals only; each needs a go)
- [ ] Path-cost (grid A*) frontier allocation in bench_frontier_allocation.py: 500 scenarios, seeds 0-499, 2 maps. Fails if true path is <3% shorter than with straight-line cost on either map. Offline, a few hours. Recommended first.
- [ ] Execution-aware penalty in frontier_coordinator.py: 2 robots, 5 seeds per arm. Fails if failed goals are not down >=30% or coverage drops >5%. 2-3 h gated sim.
- Papers: 2604.03042 is DP-GMM frontier prioritisation for multi-drone exploration (not comms blackouts); 2603.07973 VORL-EXPLORE is grid-world, compares greedy/Hungarian/auction; 2611.20558 is a single sim run, not useful.
- [ ] Rerun visual SLAM to confirm the 0/3 is the test bug (cafe spawn yaw -1.57 not rotated).
