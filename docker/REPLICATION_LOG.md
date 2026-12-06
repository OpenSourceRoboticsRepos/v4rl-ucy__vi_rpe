---
venue: RAL
year: 2018
repo: v4rl-ucy__vi_rpe
url: https://github.com/v4rl-ucy/vi_rpe
commit: 20c0eed
paper: "VI-RPE: Visual-Inertial Relative Pose Estimation for Aerial Vehicles"
languages: C++ (ROS 1 catkin)
ros: ROS 1 Melodic (upstream tested on Indigo)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/demo.launch, docker/msf_demo_overrides.yaml, docker/sim/virpe_traj.py, docker/sim/virpe_sim.py, docker/sim/virpe_eval.py
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: synthetic (no recorded data published; a 60 s LED-constellation + IMU sequence with ground truth is generated in the container)
demo: synthetic master/slave UAV sequence -> pf_mpe (LED detection + P3P + particle filter) -> vi_rpe (REF mode) -> ethzasl_msf pose_sensor (IMU fusion); errors vs ground truth
run_command: docker build --progress=plain -t osrr/v4rl-ucy__vi_rpe:demo . && docker run --rm --name osrr_virpe -e ROS_DOMAIN_ID=257 osrr/v4rl-ucy__vi_rpe:demo
result: partial
result_detail: "synthetic 60 s, ~3.9 m range: pf_mpe pose on 1200/1200 frames, RMSE 4.1 cm / 0.59 deg; VI-RPE+MSF RMSE 2.0 cm (max 10 cm) / 0.18 deg, within the paper's 2-15 cm; [demo] RESULT: PASS"
fixes: pinned all ethz-asl/VIS4ROB-lab dependencies by commit; CATKIN_IGNORE minkindr_python, msf_eval and the ethzasl_msf metapackage; keep CATKIN testing enabled (msf_timing calls catkin_add_gtest unconditionally); use the 5-LED s900_v1_frontal constellation (pf_mpe init hard-codes >= 5 detections); sim clock starts at 100 s so vi_rpe's first-odometry anchoring branch runs; MSF pose measurement noise raised to 3 cm / 0.02 rad
image_size: 2.45 GB
build_minutes: 4
work_minutes: 30
date: "2026-12-06"
---

## Summary

VI-RPE builds and runs on ROS Melodic, CPU only, together with the rest of its pipeline. That pipeline is pf_mpe (PF-enhanced monocular LED pose estimator, VIS4ROB-lab), the vi_rpe frame-chaining node from this repo, and the ethzasl_msf pose_sensor EKF that fuses the result with the slave IMU. The authors published no recorded data: the paper's "datasets-code" page lists only code for VI-RPE. The demo therefore uses a **synthetic** sequence with ground truth. A master UAV hovers with drift and carries the 5-LED S900 constellation from the repo. A slave UAV about 3.9 m away moves while its camera (the repo's mv_26805864 calibration, 752x480 at 20 Hz) sees the LEDs. The slave has an IMU at 200 Hz with noise and bias. Master odometry arrives at 20 Hz with a 1.5 s communication dropout.

On this sequence the fused relative pose has a position RMSE of 2.0 cm (max 10 cm) and a rotation RMSE of 0.18 deg. The paper reports 2 to 15 cm on real Mocap data up to 5 m. The two are not directly comparable: the synthetic data is idealised.

## Repository

- `src/vi_rpe.cc` and `include/vi_rpe/vi_rpe.h` hold the `amsf::ViRpe` node. REF mode chains `T_L_Master * T_Master_Marker * T_Mk_C` and handles the master-odometry gaps. It also turns a goal given in the master or world frame into a `command/pose`.
- `src/waypoint_planner.cc` is a small waypoint sequencer.
- `parameters/` holds the LED constellations, the camera calibration, MSF parameters, controller parameters and OKVIS/ROVIO configs.
- `resources/` holds the Gazebo/RotorS models and worlds.
- The core estimator is split across the external packages pf_monocular_pose_estimator and ethzasl_msf, which the README lists as dependencies.
- There is no Dockerfile, no test and no data.

## Steps

1. Read the README, the sources and the launch and parameter files. Cloned the dependencies in the scratch directory to inspect topics and conventions. pf_mpe subscribes to a `CompressedImage` and outputs the camera pose in the marker frame. MSF's `q_ic`/`p_ic` give the camera pose in the IMU frame. The MSF init service is `/msf_pose_sensor/pose_sensor/initialize_msf_scale`.
2. Fetched the open-access paper from the ETH Research Collection. It reports relative errors of 2 to 15 cm (Mocap, up to 5 m; Fig. 8 within ±0.1 m; Fig. 9 within ±0.2 m). Its datasets page lists only code.
3. Wrote the Dockerfile on `ros:melodic-perception-bionic`. All README dependencies are pinned by commit. System glog, gflags and Eigen are picked up by the *_catkin wrappers.
   - Build 1 failed: `msf_timing: catkin_add_gtest() is not available when tests are not enabled`. Fixed by dropping `-DCATKIN_ENABLE_TESTING=OFF`.
   - Build 2 built all 16 packages in about 3.5 min (load around 10).
4. Wrote the synthetic simulator, the evaluator and the launch file.
   - Run 1: the evaluator printed nothing because Python stdout was buffered. Fixed with `PYTHONUNBUFFERED=1`.
   - Run 2: pf_mpe produced no poses, with FailFlag 12 ("histogram all zero"). `pose_estimator.cpp::initialise` hard-codes `if (cd<5) continue`, so initialisation needs at least 5 LED detections and the 4-LED `four_60cm_v2_frontal` set from the icarus launch can never initialise. Switched to the repo's 5-LED `s900_v1_frontal.yaml`, which matches the paper's DJI S900 master and the hard-coded `tf_master_marker_`.
   - Run 3: pf_mpe RMSE was 3.8 cm, but vi_rpe was off by exactly 2.0 m in z. The sim clock started at 1 s, below vi_rpe's 3 s gap threshold measured from `ros::Time(0)`, so the first odometry took the "continuous" branch and L became World. Started the sim clock at 100 s instead.
   - Run 4: a constant offset of (0.02, 0.4, 0.38). Because odometry arrives before any vision pose, vi_rpe anchors L with `T_LM = inv(T_Master_Marker)`, i.e. the marker frame. That is upstream behaviour, so the evaluator now models vi_rpe's anchoring exactly.
   - Run 5: PASS.
5. Added a pf_mpe timing readout and an optional outlier stress test. pf_mpe's `number_of_false_detections` parameter is exposed as `PF_FALSE_DETECTIONS`.
6. Rebuilt the image with the final files (2 min) and ran the default `docker run` without mounts: PASS.

## Result

Final default run, host load average 6.8 to 10.8 on the busy host, CPU only:

```
[eval] images=1200  pf_mpe poses=1200  vi_rpe poses=1200  msf odometry=11890  goal commands=1181
[eval] Local frame L anchored at t=0.00 s (LED-marker frame: odometry arrived before vision)
[eval] PF-MPE   (T_Mk_C, 1200 poses, 100% of frames, mean range 3.93 m): pos RMSE 0.041 m [x 0.005 y 0.026 z 0.031], max 0.121 m; rot RMSE 0.59 deg; flipped(>90deg) 0
[eval] pf_mpe processing time per frame (wall clock, CPU): mean 16.42 ms, max 25.00 ms
[eval] VI-RPE   (T_L_C, 1200 poses): pos RMSE 0.042 m [x 0.008 y 0.026 z 0.031], max 0.140 m; rot RMSE 0.60 deg
[eval] VI-RPE+MSF (T_L_S at IMU rate, 10866 samples after t=5.7 s): pos RMSE 0.020 m [x 0.008 y 0.013 z 0.013], max 0.102 m; rot RMSE 0.18 deg
[eval] Slave-in-master-frame position error: RMSE 0.020 m [x 0.008 y 0.013 z 0.013], max 0.102 m
[eval] during the 1.5 s master-odometry dropout: mean error 0.056 m, max 0.102 m
[eval] goal command in L vs. ground-truth goal: RMSE 0.009 m over 1100 commands
[eval] paper (RA-L 2018, Sec. V-C/VI, real Mocap data, up to 5 m): relative error 2-15 cm (Fig. 8: within +-0.1 m)
[demo] RESULT: PASS (pf_mpe RMSE 0.041 m, VI-RPE+MSF RMSE 0.020 m / 0.18 deg)
```

Outlier stress runs, in which pf_mpe injects random false LED detections inside its ROI on every frame. These are not part of the default PASS criterion:

| false detections / frame | pf_mpe RMSE | VI-RPE+MSF RMSE | max error |
|---|---|---|---|
| 0 (default) | 4.1 cm / 0.59 deg | 2.0 cm / 0.18 deg | 10 cm |
| 1 | 17.6 cm / 2.5 deg | 16.4 cm / 0.70 deg | 1.23 m |
| 3 | 44 cm / 6.8 deg | 44 cm / 2.9 deg | 2.04 m |

With 3 false detections per frame, pf_mpe's mean processing time was 14.8 ms per frame. Under per-frame outliers the tracker keeps a pose on every frame, but with spikes of up to 1 to 2 m. The paper's robustness claim (Fig. 5/6/7) is about real detection clutter, and this replication did not reproduce it quantitatively.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/v4rl-ucy__vi_rpe.git
cd v4rl-ucy__vi_rpe
docker build --progress=plain -t osrr/v4rl-ucy__vi_rpe:demo .
docker run --rm --name osrr_virpe -e ROS_DOMAIN_ID=257 osrr/v4rl-ucy__vi_rpe:demo
# options: -e DEMO_DURATION=60 -e DEMO_RTF=1.0 -e PF_FALSE_DETECTIONS=1 -v $PWD/out:/out (msf_vs_gt.csv + first frame)
```

The ROS master runs on port 11300+ROS_DOMAIN_ID (11557). The run takes about 70 s of wall time for 60 s of sim time.

## Limitations / notes

- **Data is synthetic.** No recorded bags or Mocap data are public. The images are clean, ideal LED blobs plus Gaussian pixel noise. There is no motion blur, no flare, no real clutter, the camera calibration is perfect, and the timing between the UAVs is perfect. The 2 cm fused error is therefore optimistic next to the paper's real-world 2 to 15 cm. Only the order of magnitude and the pipeline behaviour are comparable.
- The master odometry is the master's exact ground truth. In the paper it comes from the master's VI-SLAM or Mocap.
- The MSF pose-measurement noise was raised to 3 cm / 0.02 rad (`docker/msf_demo_overrides.yaml`). The repo's 5 mm / 0.005 rad is too small for a 5-LED constellation at about 4 m. All other MSF parameters come from `parameters/icarus/msf_parameters_sim_visensor_frontal.yaml`, and the simulator's camera extrinsics equal its `q_ic`/`p_ic`.
- The closed-loop parts were not run: MPC control, the RotorS/Gazebo simulation, the visensor_simulator photo-realistic images and OKVIS/ROVIO on the master. vi_rpe's goal-to-command output was checked open-loop (0.9 cm RMSE against the ground-truth goal).
- Two upstream quirks, documented in CLAUDE.md:
  - pf_mpe needs at least 5 LEDs, so `four_60cm_v2_frontal.yaml` cannot initialise.
  - vi_rpe's anchoring of the Local frame depends on absolute timestamps: L = World if the first odometry stamp is below 3 s.
- CPU only. The GPU was down and none is needed.
- Reviewer note (result changed from success to partial): the estimator (LED-constellation particle-filter pose plus MSF visual-inertial fusion) runs and is accurate on a noise-controlled synthetic sequence generated for this replication (2.0 cm / 0.18 deg RMSE). The paper's experiments are real flights with two UAVs and motion-capture ground truth, and no recorded data is public, so the paper's reported accuracy under real camera, LED-detection and IMU conditions was not checked.
