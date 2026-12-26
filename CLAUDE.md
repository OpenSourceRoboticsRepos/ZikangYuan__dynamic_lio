# CLAUDE.md

Guidance for Claude Code (claude.ai/code) in this repository.

## What it is

Dynamic-LIO (IROS 2025, arXiv 2407.03590): LiDAR-inertial odometry for ROS 1 that removes the points of
moving objects from its map. Each sweep gets binary labels (ground / not ground). A non-ground point is
dynamic if its 1 m map voxel has too few points, or too many ground points. Points beyond 30 m stay
"undetermined" and are decided when the car comes nearer.

## Build and run

- Two catkin packages: `sr_lio` (node `lio_optimization`) and `aloam_velodyne` in `SC-PGO/` (node
  `alaserPGO`, loop closure with Scan Context and GTSAM; its other A-LOAM nodes are not used).
- Ubuntu 20.04, ROS Noetic, PCL 1.10, OpenCV 4, Ceres, GTSAM 4.0.3 (`libgtsam-dev` and `libgtsam-unstable-dev`).
- `roslaunch sr_lio lio_urban_nav.launch` (or `lio_ulhk_CA.launch`), `roslaunch aloam_velodyne
  loop_closure.launch`, then `rosbag play`. The folder `sr_lio/output` must exist. The node adds poses to
  `pose.txt` (TUM format); the loop closure node writes `final_pose.txt` when it is stopped with Ctrl-C.
- Only ULHK-CA and Urban-Nav have a config. There is none for UTBM, NCLT, ULHK-HK or KITTI.
- There are no tests and no evaluation scripts upstream.

## Architecture (`sr_lio/src`)

- `lioOptimization.cpp`: the node. `standardCloudHandler()` labels and down-samples a sweep;
  `getMeasurements()` pairs it with IMU messages; `stateEstimation()` registers it and updates two maps:
  `voxel_map` (tracking) and `voxel_map_true` (output map). `decidePoints()` handles undetermined points.
- `cloudProcessing.cpp`: range image and ground labels, for Velodyne, Ouster and Robosense.
- `optimize.cpp`: iterated Kalman filter update, then `detectDynamicLabel()`.
- `eskfEstimator.cpp`: static initialisation (3 s) and IMU prediction.
- `buildFrame()` computes a motion-compensated copy of the sweep, but the frame is made from the
  original one (`new cloudFrame(const_frame, ...)`), so the compensation has no effect.
- The thresholds are in the code, not in the config, and differ from the paper (ground share 0.1,
  ground angle 1 degree, 5 sweeps out of view). A LiDAR tilted by a few degrees gets almost no ground labels.
- `stateEstimation()` returns before the map update if the registration fails. With an empty map the node
  then follows the IMU alone and does not recover.
- Two runs of the same bag can differ: the down-sampling of a new sweep depends on how many were already
  processed (`standardCloudHandler()`), and on hard sequences a small difference grows.

## Docker (replication)

- `Dockerfile` (usage in its header) and `docker/`: `fetch_data.py` (host), `run_demo.sh`,
  `headless.launch`, `play.py` (a player that waits for the node, which drops scans when it is late),
  `evaluate.py` (ATE, values of the paper and limits), `config/utbm.yaml` and `config/kitti.yaml` (ours).
- `build_variants.sh`: changed nodes for comparison, `lio_deskew`, `lio_paper` (also the ground angle of the
  paper) and `lio_deskew_keep` (dynamic points stay in the maps). `-e NODE=<name>` selects one.
- `kitti_windows.cpp`, `build_kitti.sh`, `kitti.py`: the detection functions of the node on SemanticKITTI
  scans with given poses, and PR/RR. A stand-in: the LiDAR-only code of the authors is not public.
