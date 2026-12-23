# All open todos, sorted by what blocks them (2026-11-22)

2026-12-10: sims still blocked (load 9.5, 2.7 GB free RAM, 8.2 GB free disk). Offline work from `docs/TODO_v2.md` was done that day: path-cost bench (gate not met), sigma compare rerun, and optional launch wiring for door zones, CBF, ACC and lane keeping. Nothing committed.

Source: `todo.md`. Rule: nothing is committed or pushed. Sims only when load < 8, own ROS_DOMAIN_ID, exact PIDs.

## Status 2026-12-18 (this list is the master; the other two hold detail)
- Where things are: this file = every open item by what blocks it. `docs/TODO_v2.md` = ranked table with value, cost and sim need (use it to pick the next sim run). `docs/TODO.md` = the long October to November history and experiment notes; do not look there first.
- Legend: **heavy** = needs a sim, the GPU or a quiet machine (load < 8, one at a time). **light** = offline edit or check, safe while others train. Section A is all heavy; D and E are light.
- Duplicates found across the three files (kept, cross-referenced, not deleted): TF freeze root cause (TODO_LIST A.8, TODO_v2 #2, TODO.md "Most promising next" 1); execution-aware frontier penalty (TODO_v2 "Top five" 4 and the 2026-12-05 list); commit hygiene (TODO_v2 #13, TODO.md "Small bugs" commit items, C below); `images/` size (TODO.md, README).
- Ticked only where a file already said done or decided; nothing else could be verified from the files, so the rest stays open.

## Done this session (uncommitted)
- Robot-person distance metric in `decentral_gz_run.py` + pure `person_distances` + test
- `moving_obstacles_gz.py` publishes `/social_peds/gt`
- `decentral_nav_node.py`: walking people as moving neighbours (`PeopleTracker`, +2 tests)
- Stale todo lines ticked (explain_code, MCP prompt already shipped in ros2_doctor_mcp)
- `COMMIT_PLAN.md` (10 small commits)
- 2026-12-18: README top polished (pitch paragraph, feature table, 3-command quickstart, demo links, related tools: nav2_doctor, slam_doctor, run_hygiene); uncommitted

## A. Needs a quiet machine (load < 8) + a sim - run one at a time [heavy]
1. Crowd 4 `vo` rerun with people as neighbours: `DOM=231 BOOT=110 bash local/dgz/dgz.sh crowd 4 vo`; target < 3 person hits (was 3, min 0.12 m)
2. Live `mppi_prior` corridor 2, swap 4/8; live `vo` swap 8, corridor 4 and 8; vo vs mppi_prior vs DWB makespan
3. Resume 4-backend explorer comparison: `cd local/bench && STAGES=full2 ./run_all.sh`; 900 s builtin run with the zero-plan fix
4. 2-robot cafe run >= 10 min through the freeze window
5. LIO-SAM yaw 9 deg / 5 Hz: tune `imuRPYWeight`, `mappingProcessInterval`, `numberOfCores`
6. Re-map `crowd` with people outside the room; ODE pose guard + hip swing check
7. Wire `ped_detector.py` to a live `social_nav_node`; MuJoCo PPO 500k
8. Mecanum / Ackermann / fleet / ORB-SLAM3 / map->odom freeze / cslam / multi-floor
9. RViz GLSL map shader error (workaround coded, unverified; needs a display)

## B. Needs hardware [heavy]
- percept_doctor on a RealSense / covered-lens webcam; nav2_doctor / armdoc on a real robot; ZED X frozen-camera check

## C. Needs you (decision or outward action)
- Commits (see COMMIT_PLAN.md); push
- Publish `nav_bench_kit` (public repo); PyPI trusted publisher + `PUBLISH_PYPI=true`
- Listing on MCP catalogs / Discourse posts (outward - ask first)
- Replace `maps/map_cafe.*` with `map_cafe_raycast.*`? (phantom diagonal wall) - ticked as decided in todo.md; confirm

## D. Offline, in sibling repos [light] (not started: each is a real feature, own repo, own tests)
- ros2_doctor_mcp: port to mcp 2.x (needs the 2.x package in a venv to test); `diagnose_bag`; SSE/HTTP transport; paired `.mcp.json` example
- armdoc `/rosout` log checks; configurable expected topic rates (`--expect /scan:10`); percept_doctor vendor health topics; `/diagnostics` ingest
- Per-robot baselines (`--learn 60`, median/MAD); closed-loop fault scoreboard; labelled fault dataset
- Isolation Forest / OCSVM replay detector (after the labelled dataset)

## F. Terrain and mesh planning (design notes from the quadruped repo, 2026-12-18; nothing here run in rosnav)
Background: the quadruped repo copied `mesh_route.py` (Dijkstra mesh planner over the rough_terrain heightmap) and ran it with a Go2 policy that has a height scan. Straight line and planned route both finished 8 of 8 (goal (25,-15): straight 59-63 s, mesh 70-77 s; goal (30,10): 66-74 s vs 66-71 s), so the planner showed no benefit there. It only matters where the straight line fails.
1. [done 2026-12-19, untested with a live plan] [light] Port the slope thresholds: `--steep` (steepness layer, default 0.43 rad) and `--hdiff` (default 0.25 m) exist in `~/quadruped-dog-rl/training/terrain/mesh_route.py`; add the same two flags to `src/rosnav_bot/scripts/mesh_route.py` with unchanged defaults.
2. [heavy] Harder planner test (belongs to the quadruped repo, `docs/TODO_CURRENT.md` item 6): blind Isaac flat policy (no height scan) on the rocks world, goal (30,10), 8 robots straight vs `--steep 0.15`. Pass rule written first: mesh finishes at least 2 more of 8 than straight, or straight finishes fewer than 6 of 8. If straight is 8 of 8 again the test says nothing.
3. [done 2026-12-19, untested with a live plan] [light] Make `mesh_route.py` also write planned vs straight length, climb and steepest slope to a CSV so two routes can be compared without reading stdout.
4. [heavy] A rosnav-side check once a quiet machine exists: drive the printed `--waypoints` with the wheeled robot in `outdoor_rocks` and compare time and collisions against the straight line.

## E. Do not do
- End-to-end NN fault classifier (no labelled data); replacing exact checks (TF freeze, inactive controller)
