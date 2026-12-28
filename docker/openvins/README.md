# OpenVINS sidecar (Docker)

MSCKF visual-inertial odometry ([rpng/open_vins](https://github.com/rpng/open_vins))
run as a separate container next to rosnav_bot's sim, for comparison with the
RTAB-Map and ORB-SLAM3 backends. Same layout as `docker/orb_slam3/`.

GPLv3, so like ORB-SLAM3 it stays out of the main workspace/image; rosnav_bot
only ships `scripts/openvins_pose_bridge.py` (own code) which consumes
`/ov_msckf/poseimu` and publishes `map->odom`.

## Run

```bash
ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe slam_algo:=openvins explore:=true
docker build -t rosnav_openvins:humble -f docker/openvins/Dockerfile .   # once
docker compose up openvins                                              # separate terminal
```

`slam_algo:=openvins` forces the RGB camera on and fails loudly at launch if
the gz bridge config lacks `/imu`. Start the robot moving (rotate/translate)
so the filter can initialise; until `/ov_msckf/poseimu` arrives with an
acceptable covariance no `map->odom` is published.

## Params

- `params/kalibr_imu_chain.yaml`: noise densities converted from
  `urdf/imu.xacro` (per-sample sigma, 200 Hz) as `sigma_c = sigma_d * sqrt(rate)`.
  `test/test_imu_config_consistency.py` checks both stay in sync.
- `params/kalibr_imucam_chain.yaml`: camera intrinsics from
  `urdf/rgbd_camera.xacro` and the IMU-camera extrinsic (same as the ORB-SLAM3
  `Tbc`).
- `params/estimator_config.yaml`: MSCKF settings.

## Caveats

- Mono + IMU needs excitation to initialise; a stationary robot never starts.
- The bridge re-anchors `map->odom` when the pose jumps (silent tracker
  re-init), so TF stays continuous; see `jump_threshold_m/rad`.
- The OpenVINS ROS 2 launch file names/args vary by release; pin
  `--build-arg OPENVINS_REF=<tag>` and adjust the `CMD` if needed. Not built
  or run in this repo's CI.
