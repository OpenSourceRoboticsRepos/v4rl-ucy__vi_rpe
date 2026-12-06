# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

VI-RPE (Teixeira, Maffra, Moos, Chli, RA-L 2018): a *Slave* UAV estimates its pose relative to a *Master* UAV that carries a known constellation of LEDs. The Slave sees only a monocular camera and an IMU. The full system is split across three ROS 1 catkin packages. Only the last one lives in this repo:

1. **pf_mpe** (`VIS4ROB-lab/pf_monocular_pose_estimator`, external): LED blob detection, P3P over correspondences and a particle filter. It outputs `T_Mk_C`, the camera pose in the LED-constellation frame, on `~estimated_pose_UAV1` (PoseWithCovarianceStamped). It subscribes to `src_image_raw` as **`sensor_msgs/CompressedImage`** and to `src_camera_info`.
2. **vi_rpe** (this repo, `src/vi_rpe.cc`, namespace `amsf`, class `ViRpe`): frame chaining. In `mode:=1` (REF) it publishes `~pose_with_covariance_out = T_L_Master * T_Master_Marker * T_Mk_C`, the camera pose in a Local frame L. L is fixed to the master frame at the first master odometry message. If master odometry is missing for more than 3 s, L is re-anchored ("intermittent communication"). It also turns a goal on `command/rel_pose` (frame `/master` or `/world`) into `~command/pose`. `mode:=0` forwards the pf_mpe pose unchanged. `T_Master_Marker = (I, [0.02,-0.4,-0.38])` and the camera extrinsics are **hard-coded** in the constructor. `slaveImuCallback` is empty: the IMU fusion is done by MSF.
3. **ethzasl_msf** `msf_updates/pose_sensor` (external): an EKF that fuses `~pose_with_covariance_out` with the slave IMU. Parameter sets are in `parameters/{icarus,hummingbird,neo11}/msf_parameters_*.yaml`.

`src/waypoint_planner.cc` is a small waypoint sequencer for the MAV controller. The rest of the repo is configuration: `parameters/markers/*.yaml` (LED constellations), the camera calibration, controller/OKVIS/ROVIO parameters, and Gazebo/RotorS models and worlds in `resources/`. None of that is needed by the core node.

## Build (native, as upstream)

The README targets ROS Indigo/Kinetic, catkin_tools and the ethz-asl dependencies (catkin_simple, eigen_catkin, glog_catkin, gflags_catkin, eigen_checks, minkindr, minkindr_ros, mav_comm, ethzasl_msf, pf_monocular_pose_estimator). `catkin build vi_rpe pf_mpe msf_updates`.

## Docker (replication)

- `Dockerfile` uses ROS Melodic (`ros:melodic-perception-bionic`) and is CPU-only. All dependencies are pinned to commit hashes. `minkindr_python`, `msf_eval` and the `ethzasl_msf` metapackage are CATKIN_IGNOREd. Testing must stay enabled, because `msf_timing` calls `catkin_add_gtest` unconditionally.
- `docker/run_demo.sh` (the default CMD) starts a ROS master on port `11300+ROS_DOMAIN_ID` and runs `docker/demo.launch`.
- `docker/sim/virpe_sim.py` publishes a synthetic sequence in sim time (`/clock`). The master hovers with drift; the slave moves about 4 m in front of it. The sequence contains IMU at 200 Hz with noise and bias, 752x480 PNG images at 20 Hz with the five LEDs of `s900_v1_frontal.yaml` (pf_mpe needs >= 5) projected through the `mv_26805864` calibration, master odometry at 20 Hz with a 1.5 s dropout, and one goal. `docker/sim/virpe_traj.py` holds the ground truth and frame definitions shared with the evaluator.
- `docker/sim/virpe_eval.py` initialises MSF through `/msf_pose_sensor/pose_sensor/initialize_msf_scale` and scores the pf_mpe, vi_rpe and MSF outputs against ground truth. It prints `[demo] RESULT: PASS|FAIL`.
- `docker/msf_demo_overrides.yaml` sets the measurement noise of the MSF pose sensor.

```bash
docker build --progress=plain -t osrr/v4rl-ucy__vi_rpe:demo .
docker run --rm --name osrr_virpe -e ROS_DOMAIN_ID=257 [-e DEMO_DURATION=60] [-v $PWD/out:/out] osrr/v4rl-ucy__vi_rpe:demo
```

## Conventions / gotchas

- pf_mpe publishes the **inverse** of its internal predicted pose. Its output is the camera in the marker frame, which is what vi_rpe expects as `tf_marker_camera_last_`.
- MSF `pose_sensor/init/q_ic,p_ic` is the camera pose in the IMU frame. `pose_measurement_world_sensor: true`, so the measurement is the camera pose in L.
- The Local frame must be gravity-aligned for MSF. This holds only if the master is roughly level when the first odometry message arrives.
- L-frame anchoring depends on `timestamp_tf_world_local_` starting at 0. A first odometry stamp below 3 s (sim time starting at 0) takes the "no gap" branch, which gives L = World. Otherwise, if odometry arrives before any vision pose, `T_LM = inv(T_Master_Marker)`. The demo sim clock therefore starts at 100 s, and the evaluator models this anchoring exactly.
- pf_mpe initialisation needs **>= 5 LED detections** (hard-coded `cd<5` in `pose_estimator.cpp::initialise`), so the 4-LED `four_60cm_v2_frontal.yaml` never initialises (FailFlag 12).
