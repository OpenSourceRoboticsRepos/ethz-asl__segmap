# CLAUDE.md

## What this is
ethz-asl/segmap: segment-based place recognition / localization / SLAM in 3D LiDAR point clouds.
It started as SegMatch (Dubé et al., ICRA 2017, "SegMatch: Segment based place recognition in 3D
point clouds") and later became SegMap (RSS 2018 / IJRR 2019, learned CNN segment descriptors).
Pipeline: a local map around the robot (dynamic voxel grid) is segmented by incremental region
growing (Euclidean distance or smoothness constraints); each segment gets a descriptor
(hand-crafted 7-D eigenvalue features, ensemble of shape functions, or the SegMap CNN); candidate
segment matches are retrieved in descriptor space (kNN + hard threshold; the original random
forest was removed: `OpenCvRandomForest::load` -> "RF is not implemented anymore"); geometric
verification (incremental / partitioned / graph-based geometric consistency) turns match clusters
into a 6-DoF place recognition, which is added as a loop closure to the laser_slam pose graph
(GTSAM iSAM2, ICP odometry from libpointmatcher).

## Layout
- `segmatch/` (C++ lib): `segmatch.cpp` (orchestration), `local_map`, `dynamic_voxel_grid`,
  `segmenters/` (incremental region growing), `descriptors/` (`eigenvalue_based`,
  `ensemble_shape_functions`, `cnn` -> tf_graph_executor), `opencv_random_forest.cpp`
  (actually a libnabo kNN + feature-distance threshold matcher), `recognizers/` (geometric
  verification). gtests in `segmatch/test/`.
- `segmatch_ros/`: `SegMatchWorker` (ROS params, publishing, target map handling).
- `segmapper/`: `segmapper_node` = laser_slam workers + SegMatch thread. Launch/config in
  `segmapper/launch/kitti/` (`kitti_loop_closure.launch/.yaml` = SegMatch with eigen features,
  `cnn_kitti_loop_closure` = SegMap CNN, `kitti_localization`).
- `tf_graph_executor/`: TensorFlow C++ wrapper (needs tensorflow_ros_cpp), used only by the CNN.
- `segmappy/`: Python/TensorFlow training & evaluation of the SegMap CNN (not used here).
- `dependencies.rosinstall`: laser_slam (unpinned) + pinned *_catkin wrappers, libpointmatcher,
  libnabo, minkindr, gtsam_catkin (clones bitbucket gtborg/gtsam, still answers), pcl_catkin
  (source build of ethz-asl/pcl 1.8.0), tensorflow_ros_cpp.

## Build (upstream way)
Ubuntu 16.04 / ROS Kinetic, `wstool merge dependencies.rosinstall`, build tensorflow_ros_cpp
(TF 1.8), then `catkin build segmapper`.

## Run (upstream way)
Copy `segmap_data` (robotics.ethz.ch/~asl-datasets/segmap/segmap_data, now unreachable) to
`~/.segmap/`, then `roslaunch segmapper kitti_loop_closure.launch` (plays
`~/.segmap/kitti/2011_09_30_drive_18.bag` = KITTI odometry seq. 05, opens rviz).

## Docker (replication, SegMatch only, no TensorFlow)
- `Dockerfile`: `ros:melodic-perception-bionic`; copies only segmatch, segmatch_ros, segmapper;
  deps from the rosinstall minus tensorflow_ros_cpp and pcl_catkin; laser_slam pinned to 4aabe54;
  `docker/stubs/pcl_catkin` exports system PCL 1.8.1; `docker/stubs/tf_graph_executor` keeps the
  upstream header but aborts if called (CNN path disabled). `catkin build -j3 segmapper`.
- Data: `docker/fetch_kitti_drive18.sh` fetches only the OXTS + Velodyne byte ranges of KITTI raw
  `2011_09_30_drive_0018_sync.zip` (~5.5 GB into a sparse file) + calib;
  `docker/kitti_raw_to_bag.py` rebuilds the demo bag (`/velodyne_points` frame `velodyne`,
  `/tf` world->velodyne from OXTS) and a GT csv.
- `docker/run_demo.sh` (default CMD): roscore on `ROS_MASTER_PORT`, `docker/segmatch_kitti_headless.launch`
  (upstream kitti_loop_closure.yaml, no rviz), `rosbag play --clock` of the whole sequence,
  then `docker/eval_loop_closures.py` compares each loop closure's relative pose a_T_a_b (printed by a
  logging-only sed patch of the cloned laser_slam `incremental_estimator.cpp`) with the OXTS
  ground truth (TRUE if <= 3 m / 10 deg), groups closures into revisit events, prints Benchmarker
  timings and `[demo] RESULT: PASS|FAIL` (PASS = 0 false and >= 12 true loop closures, the paper's
  KITTI 05 numbers).
- `docker/run_tests.sh`: segmatch gtests (74 tests).

```
docker build --progress=plain -t osrr/ethz-asl__segmap:demo .
docker run --rm --cpus=3 --name osrr_segmap -e ROS_DOMAIN_ID=409 -e ROS_MASTER_PORT=11709 \
    -v /path/to/cache:/data osrr/ethz-asl__segmap:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ethz-asl__segmap:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ethz-asl__segmap:demo osrr/ethz-asl__segmap:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
