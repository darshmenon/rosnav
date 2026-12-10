# All open todos, sorted by what blocks them (2026-11-22)

Source: `todo.md`. Rule: nothing is committed or pushed. Sims only when load < 8, own ROS_DOMAIN_ID, exact PIDs.

## Done this session (uncommitted)
- Robot-person distance metric in `decentral_gz_run.py` + pure `person_distances` + test
- `moving_obstacles_gz.py` publishes `/social_peds/gt`
- `decentral_nav_node.py`: walking people as moving neighbours (`PeopleTracker`, +2 tests)
- Stale todo lines ticked (explain_code, MCP prompt already shipped in ros2_doctor_mcp)
- `COMMIT_PLAN.md` (10 small commits)

## A. Needs a quiet machine (load < 8) + a sim - run one at a time
1. Crowd 4 `vo` rerun with people as neighbours: `DOM=231 BOOT=110 bash local/dgz/dgz.sh crowd 4 vo`; target < 3 person hits (was 3, min 0.12 m)
2. Live `mppi_prior` corridor 2, swap 4/8; live `vo` swap 8, corridor 4 and 8; vo vs mppi_prior vs DWB makespan
3. Resume 4-backend explorer comparison: `cd local/bench && STAGES=full2 ./run_all.sh`; 900 s builtin run with the zero-plan fix
4. 2-robot cafe run >= 10 min through the freeze window
5. LIO-SAM yaw 9 deg / 5 Hz: tune `imuRPYWeight`, `mappingProcessInterval`, `numberOfCores`
6. Re-map `crowd` with people outside the room; ODE pose guard + hip swing check
7. Wire `ped_detector.py` to a live `social_nav_node`; MuJoCo PPO 500k
8. Mecanum / Ackermann / fleet / ORB-SLAM3 / map->odom freeze / cslam / multi-floor
9. RViz GLSL map shader error (workaround coded, unverified; needs a display)

## B. Needs hardware
- percept_doctor on a RealSense / covered-lens webcam; nav2_doctor / armdoc on a real robot; ZED X frozen-camera check

## C. Needs you (decision or outward action)
- Commits (see COMMIT_PLAN.md); push
- Publish `nav_bench_kit` (public repo); PyPI trusted publisher + `PUBLISH_PYPI=true`
- Listing on MCP catalogs / Discourse posts (outward - ask first)
- Replace `maps/map_cafe.*` with `map_cafe_raycast.*`? (phantom diagonal wall) - ticked as decided in todo.md; confirm

## D. Offline, in sibling repos (not started: each is a real feature, own repo, own tests)
- ros2_doctor_mcp: port to mcp 2.x (needs the 2.x package in a venv to test); `diagnose_bag`; SSE/HTTP transport; paired `.mcp.json` example
- armdoc `/rosout` log checks; configurable expected topic rates (`--expect /scan:10`); percept_doctor vendor health topics; `/diagnostics` ingest
- Per-robot baselines (`--learn 60`, median/MAD); closed-loop fault scoreboard; labelled fault dataset
- Isolation Forest / OCSVM replay detector (after the labelled dataset)

## E. Do not do
- End-to-end NN fault classifier (no labelled data); replacing exact checks (TF freeze, inactive controller)
