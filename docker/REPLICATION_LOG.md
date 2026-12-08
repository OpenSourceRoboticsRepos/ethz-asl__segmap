---
venue: ICRA
year: 2017
repo: ethz-asl__segmap
url: https://github.com/ethz-asl/segmap
commit: 7b9b258
paper: "SegMatch: Segment based place recognition in 3D point clouds"
languages: C++, Python (segmappy, TensorFlow training, not used)
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/run_tests.sh, docker/fetch_kitti_drive18.sh, docker/kitti_raw_to_bag.py, docker/eval_loop_closures.py, docker/segmatch_kitti_headless.launch, docker/stubs/pcl_catkin, docker/stubs/tf_graph_executor
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: downloaded KITTI raw 2011_09_30_drive_0018 (= KITTI odometry seq. 05) Velodyne + OXTS byte ranges of the sync zip (5.5 GB, HTTP range) + calib, converted to a 5.5 GB bag; the authors' segmap_data demo bag server is dead
demo: segmapper (laser_slam + SegMatch with eigenvalue descriptors, kNN/threshold matching, incremental geometric verification) on the whole KITTI 05 sequence at 1x real time, headless; every loop closure's relative pose checked against the OXTS ground truth
run_command: docker build --progress=plain -t osrr/ethz-asl__segmap:demo . && docker run --rm --cpus=3 --name osrr_segmap -e ROS_DOMAIN_ID=409 -e ROS_MASTER_PORT=11709 -v <data>:/data osrr/ethz-asl__segmap:demo
result: success
result_detail: "KITTI 05 (287 s, 1x, --cpus=3): 152 loop closures, 152 true / 0 false vs GT (mean err 0.42 m / 0.99 deg, max 1.03 m / 3.98 deg), both GT revisits detected (paper: 12 true / 0 false); SegMatch loop 119 ms mean; segmatch gtests 74/74 passed"
fixes: segmap_data demo bag unreachable (robotics.ethz.ch times out) -> bag rebuilt from KITTI raw drive_0018 Velodyne+OXTS fetched by HTTP range; TensorFlow/tensorflow_ros_cpp not built -> tf_graph_executor stub package with the upstream header (CNN path aborts if called); pcl_catkin source build -> stub exporting system PCL 1.8.1; laser_slam (unpinned) pinned to 4aabe54 and laser_slam_tools ignored; stub CMake needed catkin_package before add_library; XML comment with a double hyphen broke the headless launch; logging-only sed patch in the cloned laser_slam to print each loop closure's relative pose for GT evaluation
image_size: 2.87 GB
build_minutes: 12
work_minutes: 75
date: "2026-12-08"
---

## Summary

The non-neural SegMatch pipeline of ethz-asl/segmap (HEAD 7b9b258) builds in a ROS 1 Melodic
image without TensorFlow and reproduces the paper's online loop-closure experiment (Sec. IV-E)
on KITTI odometry sequence 05. In the full 287 s sequence played at real-time rate with 3 CPUs,
segmapper reported 152 loop closures. All 152 agree with the ground-truth relative pose (mean
error 0.42 m / 0.99 deg, max 1.03 m / 3.98 deg), so there were 0 false positives. They cover both
places where the car revisits its path. The paper reports 12 true and 0 false loop closures, so
the claim is met (more true closures, still none false). The segmatch gtest suite passes (74/74).
The CNN descriptors (SegMap, TensorFlow) were not built and no training was run.

## Repository

- `segmatch/` C++ library: local map (dynamic voxel grid), incremental region-growing
  segmenters, descriptors (eigenvalue-based 7-D, ensemble of shape functions, CNN), matcher
  (`opencv_random_forest.cpp`, which is now a libnabo kNN with a feature-distance threshold: the
  random forest from the paper has been removed upstream, "RF is not implemented anymore"), and
  geometric verification recognizers.
- `segmatch_ros/`, `segmapper/` (node, KITTI launch and config), `tf_graph_executor/` (TensorFlow
  C++ wrapper), `segmappy/` (TensorFlow training), `dependencies.rosinstall` (laser_slam back-end
  plus the ETH `*_catkin` wrappers, gtsam, libpointmatcher, tensorflow_ros_cpp).
- Upstream target: Ubuntu 16.04 / Kinetic, TensorFlow 1.8 required even when it is unused. The
  demo needs `segmap_data` from robotics.ethz.ch.
- The local clone is shallow (1 commit). The upstream branches do not contain the original 2017
  `segmatch` code with the OpenCV random forest.

## Steps

1. I read the README, the package manifests, the launch and config files, and the paper (arXiv
   1609.07720). The paper's quantitative claims are: on KITTI 05, 12 true and 0 false loop
   closures (Sec. IV-E); Table II gives localization timings on KITTI 00 (segmentation ~429 ms,
   total ~796 ms for RF_eigen, i7-4900MQ); the method runs at ~1 Hz. The repository's
   `kitti_loop_closure.launch` plays `2011_09_30_drive_18.bag`, which is KITTI raw drive 0018 =
   odometry sequence 05, the paper's loop-closure sequence.
2. Data: `robotics.ethz.ch/~asl-datasets/segmap/segmap_data` times out (as in the earlier
   ETH-ASL replications), the ethz-asl.github.io/datasets index has no SegMap entry, and the
   Research Collection search answers "Access Restricted". KITTI raw is still on S3. The sync zip
   is 11.3 GB, but its members are stored uncompressed and the OXTS files (first 1.6 MB) and the
   Velodyne scans (last 5.5 GB) are contiguous. `docker/fetch_kitti_drive18.sh` downloads only
   those byte ranges into a sparse file (~25 min at about 2.7 MB/s; a first try that fetched one
   member per request was 10x slower). `docker/kitti_raw_to_bag.py` reads the zip directly and
   writes `/velodyne_points` (frame `velodyne`, x y z intensity) plus `/tf` world->velodyne from the
   OXTS pose (KITTI devkit Mercator conversion composed with calib_imu_to_velo), and a GT CSV.
   This is what `kitti_loop_closure.yaml` expects (odom_frame `world`, sensor_frame `velodyne`).
   Result: 2762 scans, 287.6 s, 2206 m path (paper: 2.2 km, 287 s).
3. Dockerfile on `ros:melodic-perception-bionic`. Only segmatch, segmatch_ros and segmapper are
   copied into the workspace. The rosinstall is used without tensorflow_ros_cpp and pcl_catkin.
   `docker/stubs/pcl_catkin` exports system PCL 1.8.1. `docker/stubs/tf_graph_executor` reuses
   the upstream header with a stub implementation that aborts, so `segmatch` (which always
   compiles `descriptors/cnn.cpp`) links without TensorFlow. laser_slam is pinned to 4aabe54 and
   laser_slam_tools (octomap) is ignored. gtsam_catkin still clones from bitbucket gtborg/gtsam,
   which answers. Builds use -j3.
   - Build 1: `segmatch` failed in CMake (the error was hidden by `| tail`). I split the build into
     a dependency layer and a SegMatch layer that prints the package log on failure.
   - Build 2: `tf_graph_executor ... The library is neither a target nor built/installed
     properly`. The stub called `add_library` before `catkin_package`. Fixed; the build then
     passed (dependencies ~9 min, of which gtsam takes 8; SegMatch ~3 min).
4. Demo: `docker/run_demo.sh` starts roscore on port 11709 and the headless launch (upstream
   yaml and ICP config, no rviz). It plays the bag with `rosbag play --clock` at 1x, waits 30 s,
   then stops the nodes with SIGINT. The first run failed with `Invalid roslaunch XML syntax`: a
   `--clock` inside an XML comment. Fixed.
5. Run 1 (checking only the GT distance between the two loop-closure poses, threshold 10 m): 139
   closures, 16 "false". All 16 were 10-20 m apart. This was a flaw in the check, not in SegMatch:
   time_a/time_b are the trajectory poses closest to the matched segments, which can be tens of
   metres apart. To test the real constraint, a logging-only `sed` patch in the cloned laser_slam
   `incremental_estimator.cpp` prints each loop closure's relative pose `a_T_a_b` (the value
   added to the pose graph). `eval_loop_closures.py` compares it with the GT
   `inv(T_w_a) * T_w_b`: TRUE if within 3 m and 10 deg.
6. Run 2: 143/143 true, max error 1.23 m, grouped into 2 revisit events. The GT trajectory has
   exactly 2 revisit spans (t = 134-164 s and 241-275 s, within 10 m of a pose at least 60 s
   older). The pass criterion is the paper's claim, counted per loop closure: 0 false and at
   least 12 true.
7. Run 3 (final, default command, reusing the cached bag): PASS (below). Unit tests:
   `run_tests.sh` gave `Summary: 74 tests, 0 errors, 0 failures, 0 skipped`.

## Result

Run 3, host load average 3.5-4.5 on 16 cores (load at start 3.68, at end 3.53 / 4.12 / 3.94);
the container was limited to `--cpus=3` and used ~1.5 cores:

```
[demo] playing /data/2011_09_30_drive_18.bag at rate 1.0
[demo] bag finished after 290 s wall; waiting 30 s for SegMatch to drain
[demo] #      t_a[s]   t_b[s]  GT|a-b|[m]  err_t[m] err_r[deg]  verdict
[demo] 1        59.9    139.0        0.51      0.07       1.86  TRUE
[demo] 2        61.1    140.0        0.97      0.18       0.66  TRUE
...
[demo] event  1: t_b  139.0- 164.6 s <-> t_a   59.9-  84.1 s, 102 closures (102 true), max err_t 0.79 m -> TRUE
[demo] event  2: t_b  255.9- 276.0 s <-> t_a    5.8- 164.8 s,  50 closures (50 true), max err_t 1.03 m -> TRUE
[demo] Times.SM:                                                             118.79 (58.62)
[demo] Times.SM.ProcessLoopClosure:                                          152.25 (48.77)
[demo] Times.SM.Update:                                                      23.04 (6.51)
[demo] Times.SM.UpdateLocalMap:                                              19.90 (6.87)
[demo] Times.SM.Worker:                                                      82.91 (54.23)
[demo] Times.SM.Worker.Describe:                                             0.72 (0.23)
[demo] Times.SM.Worker.FindMatches:                                          5.39 (2.81)
[demo] Times.SM.Worker.Publish:                                              44.65 (42.44)
[demo] Times.SM.Worker.Recognition:                                          1.63 (2.33)
[demo] Times.SM.Worker.Segmenter:                                            7.89 (3.24)
[demo] Values.SM.NumValidSegments:                                           56.70 (15.74)
[demo] Values.SM.TargetMapSegments:                                          750.03 (425.78)
[demo] loop closures: 152 found (152 with pose), 152 true, 0 false (tol 3.0 m / 10 deg)
[demo] loop-closure events: 2, true: 2, false: 0
[demo] paper (ICRA 2017, Sec. IV-E, KITTI 05): 12 true positive and 0 false positive loop closures
[demo] RESULT: PASS
```

Over all 152 closures the error is 0.42 m / 0.99 deg on average and at most 1.03 m / 3.98 deg.
The three runs were consistent: 139, 143 and 152 closures, all correct when checked by relative
pose. The count varies with timing because the system runs live in real time.

Comparison with the paper:
- Loop closures on KITTI 05: paper 12 true, 0 false; here 152 true, 0 false. Every revisit was
  detected. The code is newer than the paper and runs a segmentation on every new scan
  (`distance_between_segmentations_m: 0`), with incremental recognition, so it emits many more
  closures per revisit.
- Timing: the paper's Table II is for its localization experiment on KITTI 00 (segmentation
  ~429 ms, description 1.4 ms, matching ~290 ms, geometric verification ~76 ms). Here the
  incremental segmenter takes 7.9 ms, description 0.7 ms, matching 5.4 ms and recognition 1.6 ms
  per update. A full SegMatch iteration takes 119 ms on average (83 ms in the worker, 45 ms of it
  publishing), so the system keeps up with 1x playback on 3 CPUs. This is well within the paper's
  ~1 Hz real-time claim. The configurations differ, so this is not a like-for-like comparison.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-asl__segmap.git
cd ethz-asl__segmap
docker build --progress=plain -t osrr/ethz-asl__segmap:demo .
# <data> needs ~12 GB free: the first run downloads ~5.5 GB of KITTI raw drive 0018 by HTTP range
# and writes a 5.5 GB bag; later runs reuse both.
docker run --rm --cpus=3 --name osrr_segmap -e ROS_DOMAIN_ID=409 -e ROS_MASTER_PORT=11709 \
    -v <data>:/data osrr/ethz-asl__segmap:demo
# unit tests
docker run --rm --cpus=3 osrr/ethz-asl__segmap:demo /segmap_docker/run_tests.sh
```

Outputs are written to `<data>/out/` (`segmapper.log`, `rosbag_play.log`, `roscore.log`).
Environment options: `PLAY_RATE` (1.0), `PASS_MIN_TP` (12), `TRANS_TOL_M` (3),
`ROT_TOL_DEG` (10), `EVENT_GAP_S` (10), `SETTLE_S` (30).

## Comparison with Try to Start It! (2018)

The RA-L 2019 study, "Try to Start It! The Challenge of Reusing Code in Robotics Research",
reviewed this repository as ref. [28], under the name "segmap".
- **Table I:** the README listed Ubuntu 14.04, ROS Indigo, C++, and python-wstool, doxygen and
  autoconf as dependencies.
- **Fig. 5:** the repository was in the "Build: Failure" group.
- **Table III:** the error was `[CMakeFiles/segmatch_ros.dir/src/segmatch_worker.cpp.o] Error 1`,
  with Fix = No. No working image was made, and the repository is not in Tables IV/V.

What is fixed now:
- `segmatch_ros` (including `segmatch_worker.cpp`) and the rest of the SegMatch stack now
  compile, on Ubuntu 18.04 / ROS Melodic with -j3.
- The code has changed a lot since 2018: the ICRA 2017 `segmatch` repository became `segmap`
  (last commit 2021-03-17), and the rosinstall now pins most dependencies.
- The 2018 compile error therefore no longer occurs. The paper does not give its root cause, so I
  cannot say which change fixed it.
- The documented example (`kitti_loop_closure`) now runs and reproduces the paper's KITTI 05
  loop-closure result.

What still occurs:
- The README still names old platforms (Ubuntu 14.04/16.04, Indigo/Kinetic) and gives no
  Melodic or Noetic path.
- Dependencies are still partly unpinned: laser_slam is taken from HEAD (pinned to 4aabe54
  here).
- Heavy source builds remain: gtsam_catkin clones from bitbucket and takes ~8 min; pcl_catkin
  would build a PCL fork, which I replaced with system PCL.

What is new since 2018:
- **TensorFlow is now a build dependency.** The added CNN code (`tf_graph_executor` ->
  tensorflow_ros_cpp, TF 1.8, which must be compiled from source on 16.04/18.04) is needed even
  for the non-neural SegMatch pipeline. Here it is bypassed with a stub package.
- **The demo data is unreachable.** The `segmap_data` server (robotics.ethz.ch) times out; I
  rebuilt the bag from KITTI raw.
- **The paper's random forest is gone.** The classifier was removed from the code ("RF is not
  implemented anymore") and replaced by kNN plus a feature-distance threshold matcher.

So the 2018 build failure is gone. The new barriers are an optional-but-required TensorFlow
dependency and dead data links, not compile errors.

## Limitations / notes

- This is HEAD of segmap, not the 2017 code. The paper's random-forest segment classifier no
  longer exists in the repository (`OpenCvRandomForest::load` -> "RF is not implemented
  anymore"). The shipped KITTI config uses the same eigenvalue features with a kNN plus
  feature-distance threshold matcher and the later incremental segmenter and recognizer
  (RA-L 2018). The original 2017 code is not in the clone or in the upstream branches, and it
  would need OpenCV 2.4 `CvRTrees` and a trained forest that is no longer downloadable. The
  paper's ROC curves, localization runs (Fig. 5, KITTI 00, 90 runs) and Table II were therefore
  not reproduced; only the online loop-closure result on KITTI 05 (Sec. IV-E) was.
- The demo bag is a reconstruction. I could not check the original `2011_09_30_drive_18.bag`.
  The odometry prior here (`/tf` world->velodyne) is the OXTS GPS/INS pose, as in kitti2bag-style
  bags. The loop-closure check uses relative poses, so drift does not affect the verdict.
- TensorFlow, the CNN descriptors (SegMap) and segmappy are not built and nothing was trained.
  The `tf_graph_executor` stub aborts if the CNN launch file is used. CPU only; no GPU needed.
- The only change to compiled code is a logging line added with `sed` to the cloned laser_slam
  dependency. No upstream-tracked file was modified.
