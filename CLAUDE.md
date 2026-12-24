# CLAUDE.md

Guidance for working in this repository.

## What it is

DDLO, "Efficient Dynamic LiDAR Odometry for Mobile Robots with Structured Point Clouds" (IROS 2024,
arXiv 2411.18443). A ROS 1 Noetic package in C++17 that extends DLO (Direct LiDAR Odometry): it
segments each scan as a range image, tracks the segments, labels them undefined / static / dynamic
with the GICP residuals and the distance moved, and keeps non-static points out of the map.

## Build and run

- Workspace build: `catkin build` (two packages: `dynamic_direct_lidar_odometry_msgs` first).
- `roslaunch dynamic_direct_lidar_odometry ddlo.launch directory:=<kantplatz bags>` (OS-0 128, `cfg/ddlo.yaml`)
- `roslaunch dynamic_direct_lidar_odometry DOALS.launch` (OS-1 64, `cfg/DOALS.yaml`); it plays a
  `row_major.bag` that is not published: the DOALS clouds are column-major and must be reordered.
  They are also staggered, so a transposition is not enough: see `docker/feed_scans.py`.
- `rviz:=false play_bag:=false` start the nodes only.

## Architecture (`dynamic_direct_lidar_odometry/`)

- `src/odometry/odom.cc`: `OdomNode::icpCB` runs the whole pipeline for a scan (filters, scan-to-scan
  and scan-to-submap GICP, segmentation, keyframes). The first scan only initialises, the second
  becomes the first target; poses start with the third.
- `src/detection/detection.cpp`: range image, residual image, ground removal, labelling, bounding
  boxes. With `odomNode/evaluation/evaluate: true` it writes the dynamic point indices of each scan
  and `poses.txt` to `evaluation/dir`.
- `src/tracking/`: Kalman filter per box, Hungarian association, `updateDynamicStatus()` (Fig. 4).
- `src/odometry/map.cc`: global map for display. `src/util/trajectories_server.cpp`: object tracks.
- `include/nano_gicp/`: NanoGICP from DLO.

## Docker

- `Dockerfile`: Noetic image that builds both packages; usage in its header.
- `docker/fetch_data.sh`: DOALS small_town_simulation (1.7 GB, public).
- `docker/run_demo.sh`: runs the sequence through `docker/headless.launch` with `docker/feed_scans.py`
  (one scan at a time, nothing dropped), then `docker/evaluate.py` (IoU, precision, recall within
  25 m; trajectory error) and `docker/summary.py` (values beside the paper, no verdict).
- `LAYOUTS` (default `clockwise recorded`) selects the point orders sent to the node: `clockwise` (what `projectResiduals`
  assumes), `recorded` (closest to the numbers of the paper) or `transposed` (staggered, fails).
- The paper's 0.48/0.78/0.49 is at a residuum threshold of 0.3 (Fig. 5); `cfg/DOALS.yaml` has 0.1.
- Runs differ because of a data race in two OpenMP loops of `detection.cpp`; `OMP_NUM_THREADS=1` avoids it.
- Runs on the CPU only.
