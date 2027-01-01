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
    scripts/exploration_log.py
    scripts/costmap_layer_attribution.py
    scripts/benchmark_passport.py
    scripts/collision_count.py
    scripts/walker_speed_cap.py
    scripts/traj_eval.py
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
    scripts/depth_to_scan.py
    scripts/feature_track_viz.py
    scripts/odom_variance_calibrator.py
    scripts/camera_explore.py
    scripts/trackability_core.py
    scripts/trackability_map.py
    scripts/click_to_goal.py
    scripts/visual_nav_gui.py
    scripts/map_jump_core.py
    scripts/map_jump_guard.py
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
    scripts/openvins_pose_bridge.py
    scripts/slam_bridge_common.py
    scripts/track_quality_report.py
    scripts/benchmark.py
    scripts/gen_terrain_speed_mask.py
    scripts/camera_terrain_speed_mask.py
    scripts/visual_health_map.py
    scripts/tracking_lost_monitor.py
    scripts/feature_lost_detector.py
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
    scripts/slam_score.py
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
  ament_add_pytest_test(test_exploration_log test/test_exploration_log.py)
  ament_add_pytest_test(test_costmap_layer_attribution test/test_costmap_layer_attribution.py)
  ament_add_pytest_test(test_benchmark_passport test/test_benchmark_passport.py)
  ament_add_pytest_test(test_benchmark_timeline_path test/test_benchmark_timeline_path.py)
  ament_add_pytest_test(test_walker_speed_cap test/test_walker_speed_cap.py)
  ament_add_pytest_test(test_traj_eval test/test_traj_eval.py)
  ament_add_pytest_test(test_cbs_planner test/test_cbs_planner.py)
  ament_add_pytest_test(test_mesh_route test/test_mesh_route.py)
  ament_add_pytest_test(test_movingai_to_map test/test_movingai_to_map.py)
  ament_add_pytest_test(test_heightmap_to_terrain test/test_heightmap_to_terrain.py)
  ament_add_pytest_test(test_stall_hunter test/test_stall_hunter.py)
  ament_add_pytest_test(test_merge_accuracy_offline test/test_merge_accuracy_offline.py)
  ament_add_pytest_test(test_summarize_vslam_variants test/test_summarize_vslam_variants.py)
  ament_add_pytest_test(test_gen_terrain_speed_mask test/test_gen_terrain_speed_mask.py)
  ament_add_pytest_test(test_gen_privacy_zone_mask test/test_gen_privacy_zone_mask.py)
  ament_add_pytest_test(test_ply_to_traversability test/test_ply_to_traversability.py)
  ament_add_pytest_test(test_pointcloud_filter test/test_pointcloud_filter.py)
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
  ament_add_pytest_test(test_task_allocator test/test_task_allocator.py)
  ament_add_pytest_test(test_fleet_manager test/test_fleet_manager.py)
  ament_add_pytest_test(test_llm_nav test/test_llm_nav.py)
  ament_add_pytest_test(test_rescore_crossing test/test_rescore_crossing.py)
  ament_add_pytest_test(test_cbf_safety_filter test/test_cbf_safety_filter.py)
  ament_add_pytest_test(test_map_to_route_graph test/test_map_to_route_graph.py)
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
  ament_add_pytest_test(test_camera_explore test/test_camera_explore.py)
  ament_add_pytest_test(test_bench_frontier_allocation test/test_bench_frontier_allocation.py)
  ament_add_pytest_test(test_benchmark_nav_matrix_labels test/test_benchmark_nav_matrix_labels.py)
  ament_add_pytest_test(test_benchmark_reporting test/test_benchmark_reporting.py)
  ament_add_pytest_test(test_collab_loop_closure test/test_collab_loop_closure.py)
  ament_add_pytest_test(test_collision_monitor test/test_collision_monitor.py)
  ament_add_pytest_test(test_collision_monitor_velocity_yaml test/test_collision_monitor_velocity_yaml.py)
  ament_add_pytest_test(test_compare_trackers_cli test/test_compare_trackers_cli.py)
  ament_add_pytest_test(test_decentral_gz_run_metric test/test_decentral_gz_run_metric.py)
  ament_add_pytest_test(test_decentral_gz_scenarios test/test_decentral_gz_scenarios.py)
  ament_add_pytest_test(test_decentral_nav_node test/test_decentral_nav_node.py)
  ament_add_pytest_test(test_decentral_nav_sim test/test_decentral_nav_sim.py)
  ament_add_pytest_test(test_drive_pattern test/test_drive_pattern.py)
  ament_add_pytest_test(test_fleet_health_progress test/test_fleet_health_progress.py)
  ament_add_pytest_test(test_frontier_coordinator_allocation test/test_frontier_coordinator_allocation.py)
  ament_add_pytest_test(test_frontier_coordinator_spurious test/test_frontier_coordinator_spurious.py)
  ament_add_pytest_test(test_frontier_detection_accuracy test/test_frontier_detection_accuracy.py)
  ament_add_pytest_test(test_frontier_policies test/test_frontier_policies.py)
  ament_add_pytest_test(test_gen_ramp_world test/test_gen_ramp_world.py)
  ament_add_pytest_test(test_gz_pose_log test/test_gz_pose_log.py)
  ament_add_pytest_test(test_int_cell_offsets test/test_int_cell_offsets.py)
  ament_add_pytest_test(test_leader_follower_trail test/test_leader_follower_trail.py)
  ament_add_pytest_test(test_lidar_degeneracy test/test_lidar_degeneracy.py)
  ament_add_pytest_test(test_lidar_degeneracy_3d test/test_lidar_degeneracy_3d.py)
  ament_add_pytest_test(test_lidar_ring_time_adapter test/test_lidar_ring_time_adapter.py)
  ament_add_pytest_test(test_lio_sam_sim_config test/test_lio_sam_sim_config.py)
  ament_add_pytest_test(test_map_accuracy_eval test/test_map_accuracy_eval.py)
  ament_add_pytest_test(test_map_consistency test/test_map_consistency.py)
  ament_add_pytest_test(test_map_merge_known test/test_map_merge_known.py)
  ament_add_pytest_test(test_map_save_prefix test/test_map_save_prefix.py)
  ament_add_pytest_test(test_map_timelapse test/test_map_timelapse.py)
  ament_add_pytest_test(test_max_speed_patch test/test_max_speed_patch.py)
  ament_add_pytest_test(test_moving_obstacles_gz test/test_moving_obstacles_gz.py)
  ament_add_pytest_test(test_multi_robot_profile test/test_multi_robot_profile.py)
  ament_add_pytest_test(test_namespace_nav2_params test/test_namespace_nav2_params.py)
  ament_add_pytest_test(test_nav2_controller_params test/test_nav2_controller_params.py)
  ament_add_pytest_test(test_nav2_doctor test/test_nav2_doctor.py)
  ament_add_pytest_test(test_nav2_watchdog_pids test/test_nav2_watchdog_pids.py)
  ament_add_pytest_test(test_nav_goal_bench test/test_nav_goal_bench.py)
  ament_add_pytest_test(test_no_duplicate_methods test/test_no_duplicate_methods.py)
  ament_add_pytest_test(test_ped_detector_core test/test_ped_detector_core.py)
  ament_add_pytest_test(test_ped_tracker_core test/test_ped_tracker_core.py)
  ament_add_pytest_test(test_pid_carrot test/test_pid_carrot.py)
  ament_add_pytest_test(test_ply_to_layered_costmap test/test_ply_to_layered_costmap.py)
  ament_add_pytest_test(test_replay_ab test/test_replay_ab.py)
  ament_add_pytest_test(test_ros_domain_audit test/test_ros_domain_audit.py)
  ament_add_pytest_test(test_rosnav_report test/test_rosnav_report.py)
  ament_add_pytest_test(test_rough_terrain_props test/test_rough_terrain_props.py)
  ament_add_pytest_test(test_route_graph test/test_route_graph.py)
  ament_add_pytest_test(test_scan_to_odom_cloud test/test_scan_to_odom_cloud.py)
  ament_add_pytest_test(test_sim_preflight test/test_sim_preflight.py)
  ament_add_pytest_test(test_skins test/test_skins.py)
  ament_add_pytest_test(test_slam3d_grid_params test/test_slam3d_grid_params.py)
  ament_add_pytest_test(test_slam_score test/test_slam_score.py)
  ament_add_pytest_test(test_slam_stall_watchdog test/test_slam_stall_watchdog.py)
  ament_add_pytest_test(test_social_force_core test/test_social_force_core.py)
  ament_add_pytest_test(test_social_nav_adversary test/test_social_nav_adversary.py)
  ament_add_pytest_test(test_social_nav_core test/test_social_nav_core.py)
  ament_add_pytest_test(test_social_nav_mujoco_env test/test_social_nav_mujoco_env.py)
  ament_add_pytest_test(test_static_checks test/test_static_checks.py)
  ament_add_pytest_test(test_terrain_ring_ground test/test_terrain_ring_ground.py)
  ament_add_pytest_test(test_terrain_traversability test/test_terrain_traversability.py)
  ament_add_pytest_test(test_tick_replay test/test_tick_replay.py)
  ament_add_pytest_test(test_watchdog_conformal test/test_watchdog_conformal.py)
  ament_add_pytest_test(test_world_to_map test/test_world_to_map.py)
  ament_add_pytest_test(test_z_drift_report test/test_z_drift_report.py)
  ament_add_pytest_test(test_click_to_goal test/test_click_to_goal.py)
  ament_add_pytest_test(test_depth_to_scan test/test_depth_to_scan.py)
  ament_add_pytest_test(test_feature_track_viz test/test_feature_track_viz.py)
  ament_add_pytest_test(test_map_jump_core test/test_map_jump_core.py)
  ament_add_pytest_test(test_odom_variance_calibrator test/test_odom_variance_calibrator.py)
  ament_add_pytest_test(test_openvins_pose_bridge test/test_openvins_pose_bridge.py)
  ament_add_pytest_test(test_rosnav_doctor_fault_matrix test/test_rosnav_doctor_fault_matrix.py)
  ament_add_pytest_test(test_scan_quality_gate_inf test/test_scan_quality_gate_inf.py)
  ament_add_pytest_test(test_trackability_core test/test_trackability_core.py)
  ament_add_pytest_test(test_tracking_lost_monitor test/test_tracking_lost_monitor.py)
  ament_add_pytest_test(test_feature_lost_detector test/test_feature_lost_detector.py)
  ament_add_pytest_test(test_rtab_extra_params test/test_rtab_extra_params.py)
  ament_add_pytest_test(test_visual_health_launch test/test_visual_health_launch.py)
  ament_add_pytest_test(test_visual_health_map test/test_visual_health_map.py)
  ament_add_pytest_test(test_visual_nav_gui test/test_visual_nav_gui.py)
  ament_add_pytest_test(test_track_quality_report test/test_track_quality_report.py)
  ament_add_pytest_test(test_imu_config_consistency test/test_imu_config_consistency.py)
  ament_add_pytest_test(test_launch_common test/test_launch_common.py)
  ament_add_pytest_test(test_launch_undefined_names test/test_launch_undefined_names.py)
  # subdirectory tests, prefixed target names (each verified once with pytest; slam_doctor/test_fault_inject.py is all-skipped, left out)
  ament_add_pytest_test(nav2_fault_inject_test_check_e2e test/nav2_fault_inject/test_check_e2e.py)
  ament_add_pytest_test(nav2_fault_inject_test_check test/nav2_fault_inject/test_check.py)
  ament_add_pytest_test(nav2_fault_inject_test_faults test/nav2_fault_inject/test_faults.py)
  ament_add_pytest_test(nav_explore_eval_test_features test/nav_explore_eval/test_features.py)
  ament_add_pytest_test(nav_explore_eval_test_metrics test/nav_explore_eval/test_metrics.py)
  ament_add_pytest_test(nav_explore_eval_test_record test/nav_explore_eval/test_record.py)
  ament_add_pytest_test(nav_explore_eval_test_worldmap test/nav_explore_eval/test_worldmap.py)
  ament_add_pytest_test(slam_doctor_test_calibrate test/slam_doctor/test_calibrate.py)
  ament_add_pytest_test(slam_doctor_test_core test/slam_doctor/test_core.py)
  ament_add_pytest_test(slam_doctor_test_integration test/slam_doctor/test_integration.py)
  ament_add_pytest_test(slam_doctor_test_slam_doctor_features test/slam_doctor/test_slam_doctor_features.py)
  ament_add_pytest_test(lio_doctor_test_cli tools/lio_doctor/test/test_cli.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tools/lio_doctor)
  ament_add_pytest_test(lio_doctor_test_core tools/lio_doctor/test/test_core.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tools/lio_doctor)
  ament_add_pytest_test(lio_doctor_test_scenarios tools/lio_doctor/test/test_scenarios.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tools/lio_doctor)
  ament_add_pytest_test(rosnav_check_test_cli tools/rosnav_check/test/test_cli.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tools/rosnav_check)
  ament_add_pytest_test(rosnav_check_test_core tools/rosnav_check/test/test_core.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tools/rosnav_check)
  ament_add_pytest_test(rosnav_check_test_mapcheck tools/rosnav_check/test/test_mapcheck.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tools/rosnav_check)
endif()

ament_package()
