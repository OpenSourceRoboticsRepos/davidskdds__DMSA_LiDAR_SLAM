# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

DMSA-SLAM (ICRA 2024, Skuddis & Haala, "DMSA - Dense Multi Scan Adjustment for LiDAR Inertial
Odometry and Global Optimization"). Offline LiDAR(-inertial) mapping as a ROS 1 (Noetic) catkin
package `dmsa_slam_ros`. It reads a rosbag directly (no `rosbag play`), runs a sliding-window
continuous-trajectory DMSA optimisation (LiDAR + preintegrated IMU) plus keyframe optimisation,
and writes `Poses.txt` (TUM: `stamp tx ty tz qx qy qz qw`) and `PointCloud.pcd` (keyframe map)
into `result_dir`. Header-only C++17 core, no external solver (own gradient-style optimiser + OpenMP).

## Architecture

- `src/main.cpp` -> `dmsa_slam_ros::spin()` (`src/dmsa_slam_ros.cpp`): loads params, iterates all
  bags in `bag_dirs` (space separated), converts each PointCloud2 to `PointCloudPlus` (per-point
  stamp + ring id, decoding depends on `sensor`: hesai/ouster/robosense/velodyne/livox*/sick/unknown,
  by field *index*), feeds IMU, publishes `/dmsa_slam/{map,submap,pose,traj}`, saves results every
  20 scans and at the end. After the bags are processed it prints
  `Processing of rosbags/s finished . . .` and then **keeps spinning forever** (must be killed).
- `include/DMSA/DmsaSlam.h` top-level algorithm; `ContinuousTrajectory.h` (sliding window,
  Barycentric Rational interpolation of control poses), `DmsaOptimizer.h`, `Gaussians.h` (voxel
  normal distributions), `MapManagement.h` (keyframe ring buffer + keyframe optimisation),
  `ImuPreintegration.h`, `OutputManagement.h` (pose file writer), `Config.h` (defaults).
- `config/slam_settings.yaml` algorithm params (same for all datasets); `config/<dataset>.yaml`
  bag paths, topics, sensor type, IMU->LiDAR extrinsics. `launch/*.launch` load both + RViz.

## Build / run (native)

Ubuntu 20.04, ROS Noetic, **Eigen 3.4.0** (`helpers/updateEigenUbuntu20.04.sh` overwrites the system
Eigen). `catkin_make` / `catkin build` in a workspace; `roslaunch dmsa_slam_ros hilti_2022.launch`
after editing `bag_dirs`/`result_dir` in the yaml.

## Docker (replication)

- `Dockerfile`: `ros:noetic-perception-focal` + Eigen 3.4.0 + evo + KISS-ICP (baseline); catkin
  workspace at `/dmsa_ws`. Default CMD `docker/run_demo.sh`.
- `docker/demo.launch`: headless launch (no RViz), args `config`, `bag`, `out`.
- `docker/run_demo.sh`: runs the node on `$BAG`, stops it at the "finished" line, then `evo_ape`
  (translation, SE(3) Umeyama) vs `$GT`, prints `[demo] RESULT: PASS|FAIL` (rmse < `$APE_MAX`).
- `docker/run_kiss_icp.sh`: KISS-ICP baseline on the same bag + same evaluation.
- `docker/fetch_hilti.sh`, `docker/filter_bag.sh`: Hilti-Oxford 2022 data (HuggingFace mirror).
- `docker/Dockerfile.fastlio` + `docker/fastlio/`: FAST-LIO2 baseline layered on the demo image
  (message-only `livox_ros_driver` stand-in; `rosbag play` in real time; env `BLIND` overrides the
  velodyne-default `blind: 2`, which diverges in the narrow exp14 basement; `BLIND=0.5` works).

```bash
docker build --progress=plain -t osrr/davidskdds__dmsa_lidar_slam:demo .
docker/fetch_hilti.sh /path/data exp14_basement_2
docker run --rm --name osrr_dmsa -e ROS_DOMAIN_ID=222 -v /path/data:/data osrr/davidskdds__dmsa_lidar_slam:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/davidskdds__dmsa_lidar_slam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/davidskdds__dmsa_lidar_slam:demo osrr/davidskdds__dmsa_lidar_slam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
