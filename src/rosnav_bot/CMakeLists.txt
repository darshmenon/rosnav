cmake_minimum_required(VERSION 3.8)
project(rosnav_bot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# C++ helper for the Python frontier explorer (BFS path-distance map, loaded via ctypes;
# the explorer falls back to pure Python if the library is missing).
add_library(rosnav_pathdist SHARED src/pathdist.cpp)
install(TARGETS rosnav_pathdist LIBRARY DESTINATION lib)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/DockToStation.action"
  "action/UndockFromStation.action"
  "srv/GetRobotStatus.srv"
)
ament_export_dependencies(rosidl_default_runtime)

# rosidl_generator_py already ament_python_install_package()'s ${PROJECT_NAME}
# from the generated tree. Overlay the existing library modules into that package.
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(
  DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/rosnav_bot/rmf
               ${CMAKE_CURRENT_SOURCE_DIR}/rosnav_bot/rl
  DESTINATION ${PYTHON_INSTALL_DIR}/rosnav_bot
)
install(
  FILES ${CMAKE_CURRENT_SOURCE_DIR}/rosnav_bot/__init__.py
  DESTINATION ${PYTHON_INSTALL_DIR}/rosnav_bot
)

install(
  PROGRAMS
    scripts/navigation.py
    scripts/mesh_route.py
    scripts/occupancy_cloud.py
    scripts/orb_pose_to_amcl.py
    scripts/kidnap_eval.py
    scripts/leader_follower.py
    scripts/pid_controller.py
    scripts/llm_nav.py
    scripts/bt_server.py
    scripts/path_planning.py
    scripts/waypoint_nav.py
    scripts/frontier_explorer.py
    scripts/viewpoint_planner.py
    scripts/gen_zone_mask.py
    scripts/bench_viewpoint_offline.py
    scripts/route_goal.py
    scripts/decentral_gz_run.py
    scripts/decentral_gz_scenarios.py
    scripts/check_odometry.py
    scripts/nav2_doctor.py
    scripts/map_timelapse.py
    scripts/reset_pose.py
    scripts/visual_amcl_fusion.py
    scripts/summarize_vslam_variants.py
    scripts/odom_tf_broadcaster.py
    scripts/tf_static_relay.py
    scripts/tf_map_relay.py
    scripts/multi_teleop.py
    scripts/fleet_manager.py
    scripts/fleet_gui.py
    scripts/collision_monitor.py
    scripts/mission_server.py
    scripts/coverage_planner.py
    scripts/task_allocator.py
    scripts/obstacle_tracker.py
    scripts/fleet_health.py
    scripts/frontier_coordinator.py
    scripts/map_fusion.py
    scripts/map_merge_known.py
    scripts/collab_loop_closure.py
    scripts/multi_map_merge.py
    scripts/priority_collision_avoidance.py
    scripts/deadlock_recovery.py
    scripts/cbs_planner.py
    scripts/bt_executor.py
    scripts/multi_coverage.py
    scripts/aruco_dock.py
    scripts/station_server.py
    scripts/yolo_detector.py
    scripts/yolo_collect.py
    scripts/yolo_train.py
    scripts/gs_capture.py
    scripts/gs_view_pointcloud.py
    scripts/gs_mask_from_splat.py
    scripts/gs_semantic_fusion.py
    scripts/gs_speed_mask_from_splat.py
    scripts/gs_merge_splats.py
    scripts/gs_suggest_capture_waypoints.py
    scripts/gs_relocalization_check.py
    scripts/gs_train_keepout.sh
    scripts/train_ppo.py
    scripts/train_frontier_ppo.py
    scripts/rl_policy_node.py
    scripts/rmf_fleet_adapter.py
    scripts/rmf_submit_task.py
    scripts/dynamic_obstacle_driver.py
    scripts/dynamic_obstacle_predictor.py
    scripts/social_nav_node.py
    scripts/prediction_watchdog.py
    scripts/online_conformal.py
    scripts/demo_social_nav.sh
    scripts/render_social_compare.py
    scripts/render_nav_showcase.py
    scripts/render_predictor_real.py
    scripts/ped_detector.py
    scripts/ped_detector_core.py
    scripts/ped_tracker_core.py
    scripts/replay_ab.py
    scripts/social_force_peds.py
    scripts/social_force_core.py
    scripts/social_metrics.py
    scripts/crossing_core.py
    scripts/scenario_schema.py
    scripts/ttc_critic.py
    scripts/ttc_corridor.py
    scripts/tool_checks.sh
    scripts/tool_report.py
    scripts/crossing_scenario.py
    scripts/benchmark_crossing.sh
    scripts/social_nav_core.py
    scripts/train_ped_predictor.py
    scripts/pointcloud_to_scan.py
    scripts/scan_quality_gate.py
    scripts/terrain_traversability.py
    scripts/ply_to_layered_costmap.py
    scripts/localization_accuracy_bench.py
    scripts/scripted_drive.py
    scripts/headless_multicam_record.py
    scripts/nav_terrain_viz.py
    scripts/nav_goal_bench.py
    scripts/nav_waypoints.py
    scripts/gz_pose_log.py
    scripts/gt_waypoint_drive.py
    scripts/lidar3d_live_viz.py
    scripts/gen_ramp_world.py
    scripts/cloud_map_builder.py
    scripts/render_terrain_3d.py
    scripts/pointcloud_filter.py
    scripts/slam_accuracy_monitor.py
    scripts/slam_debug_monitor.py
    scripts/tf_freeze_watchdog.py
    scripts/mpc_core.py
    scripts/lqr_core.py
    scripts/pulse_rates.py
    scripts/nav2_bringup_watchdog.py
    scripts/rosnav_doctor.py
    scripts/rosnav_supervisor.py
    scripts/supervisor_core.py
    scripts/rosnav_top.py
    scripts/mpc_controller.py
    scripts/decentral_nav_node.py
    scripts/tick_replay.py
    scripts/decentral_nav_sim.py
    scripts/tf_relay.py
    scripts/scan_to_odom_cloud.py
    scripts/slam_stall_watchdog.py
    scripts/slam_posegraph_autosave.py
    scripts/slam_bootstrap_motion.py
    scripts/costmap_ghost_clear.py
    scripts/orb_slam3_occupancy_bridge.py
    scripts/benchmark.py
    scripts/gen_terrain_speed_mask.py
    scripts/camera_terrain_speed_mask.py
    scripts/gen_privacy_zone_mask.py
    scripts/mapf_gazebo.py
    scripts/cbf_safety_filter.py
    scripts/door_zone_manager.py
    scripts/adas_acc.py
    scripts/lane_keeping.py
    scripts/lidar_ring_time_adapter.py
    scripts/imu_yaw_relay.py
    scripts/world_to_map.py
    scripts/drive_pattern.py
    scripts/resource_bench.py
    scripts/mapf_compare.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY launch urdf config worlds rviz maps bt_editor models meshes scenarios
  DESTINATION share/${PROJECT_NAME}
)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_frontier_explorer test/test_frontier_explorer.py)
  ament_add_pytest_test(test_viewpoint_planner test/test_viewpoint_planner.py)
  ament_add_pytest_test(test_gen_zone_mask test/test_gen_zone_mask.py)
  ament_add_pytest_test(test_frontier_env test/test_frontier_env.py)
  ament_add_pytest_test(test_coverage_order test/test_coverage_order.py)
  ament_add_pytest_test(test_coverage_start test/test_coverage_start.py)
  ament_add_pytest_test(test_coverage_robot test/test_coverage_robot.py)
  ament_add_pytest_test(test_map_thresholds test/test_map_thresholds.py)
  ament_add_pytest_test(test_crossing test/test_crossing.py)
  ament_add_pytest_test(test_scenario_schema test/test_scenario_schema.py)
  ament_add_pytest_test(test_ttc_critic test/test_ttc_critic.py)
  ament_add_pytest_test(test_ttc_corridor test/test_ttc_corridor.py)
  ament_add_pytest_test(test_tool_report test/test_tool_report.py)
  ament_add_pytest_test(test_dynamic_obstacle_predictor test/test_dynamic_obstacle_predictor.py)
  ament_add_pytest_test(test_dwb_footprint_patch test/test_dwb_footprint_patch.py)
  ament_add_pytest_test(test_mpc_core test/test_mpc_core.py)
  ament_add_pytest_test(test_lqr_core test/test_lqr_core.py)
  ament_add_pytest_test(test_pulse_rates test/test_pulse_rates.py)
  ament_add_pytest_test(test_rosnav_doctor test/test_rosnav_doctor.py)
  ament_add_pytest_test(test_supervisor_core test/test_supervisor_core.py)
  ament_add_pytest_test(test_rosnav_top test/test_rosnav_top.py)
  ament_add_pytest_test(test_resource_bench test/test_resource_bench.py)
  ament_add_pytest_test(test_orb_slam3_occupancy_bridge test/test_orb_slam3_occupancy_bridge.py)
endif()

ament_package()
