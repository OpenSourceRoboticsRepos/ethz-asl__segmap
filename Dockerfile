# SegMatch (ICRA 2017, "SegMatch: Segment based place recognition in 3D point clouds"),
# from ethz-asl/segmap (which later grew into SegMap). This image builds ONLY the non-neural
# SegMatch pipeline: incremental Euclidean segmentation + eigenvalue-based segment descriptors +
# feature-space kNN / threshold matching + incremental geometric verification, inside the
# laser_slam pose-graph back-end (segmapper node). TensorFlow / CNN descriptors are NOT built:
# tf_graph_executor is replaced by a stub (docker/stubs/tf_graph_executor) that aborts if called.
# ROS 1 Melodic, CPU only.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/ethz-asl__segmap:demo .
#
# Data: the authors' demo bag (segmap_data/kitti/2011_09_30_drive_18.bag = KITTI odometry
# sequence 05) is no longer downloadable (robotics.ethz.ch times out). docker/fetch_kitti_drive18.sh
# downloads only the Velodyne + OXTS members of the KITTI raw 2011_09_30_drive_0018_sync.zip with
# HTTP range requests (~5.5 GB) and docker/kitti_raw_to_bag.py rebuilds an equivalent bag
# (/velodyne_points + /tf world->velodyne from OXTS). Both run automatically in the demo if
# /data/2011_09_30_drive_18.bag is missing (mount a host dir with >= 12 GB free on /data).
#
# Demo (headless, plays the whole sequence 05 = 287 s, prints loop closures and a RESULT line;
# each loop closure's relative pose is checked against the OXTS ground truth):
#   docker run --rm --cpus=3 --name osrr_segmap -e ROS_DOMAIN_ID=409 -e ROS_MASTER_PORT=11709 \
#       -v /path/to/cache:/data osrr/ethz-asl__segmap:demo
#   (env: PLAY_RATE=1.0, PASS_MIN_TP=12, TRANS_TOL_M=3, ROT_TOL_DEG=10, EVENT_GAP_S=10)
# PASS = every loop closure's relative pose agrees with the OXTS ground truth (<= 3 m, <= 10 deg)
# and at least 12 true loop closures (paper, Sec. IV-E: 12 true, 0 false on KITTI 05).
# Unit tests of the segmatch library (gtest):
#   docker run --rm --cpus=3 osrr/ethz-asl__segmap:demo /segmap_docker/run_tests.sh
# Interactive shell:
#   docker run --rm -it osrr/ethz-asl__segmap:demo bash

FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        python-wstool python-catkin-tools python-yaml git curl ca-certificates unzip \
        autoconf automake libtool dh-autoreconf doxygen libtbb-dev libboost-all-dev \
        libpcl-dev ros-melodic-cmake-modules ros-melodic-tf ros-melodic-tf-conversions \
        ros-melodic-eigen-conversions ros-melodic-pcl-ros ros-melodic-pcl-conversions \
        ros-melodic-rosbag ros-melodic-visualization-msgs ros-melodic-nav-msgs \
        ros-melodic-interactive-markers python-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
# Only the SegMatch C++ packages; segmappy (TensorFlow training) and tf_graph_executor are left out.
COPY segmatch     /catkin_ws/src/segmap/segmatch
COPY segmatch_ros /catkin_ws/src/segmap/segmatch_ros
COPY segmapper    /catkin_ws/src/segmap/segmapper
COPY dependencies.rosinstall /tmp/segmap.rosinstall
COPY docker/stubs /catkin_ws/src/stubs
COPY tf_graph_executor/include /catkin_ws/src/stubs/tf_graph_executor/include

# Upstream rosinstall minus tensorflow_ros_cpp (CNN only) and pcl_catkin (replaced by a stub that
# exports the system PCL 1.8.1). laser_slam is unpinned upstream: pinned here to its last commit.
RUN python - <<'PY'
import yaml
d = yaml.safe_load(open('/tmp/segmap.rosinstall'))
d = [e for e in d if e['git']['local-name'] not in ('tensorflow_ros_cpp', 'pcl_catkin')]
for e in d:
    if e['git']['local-name'] == 'laser_slam':
        e['git']['version'] = '4aabe54'
yaml.safe_dump(d, open('/tmp/deps.rosinstall', 'w'))
PY
RUN cd src && wstool init . /tmp/deps.rosinstall && wstool update -j3 \
    && for d in */; do (cd $d && [ -d .git ] && echo "$d $(git rev-parse --short HEAD)"); done | tee /catkin_ws/dep_commits.txt \
    && touch laser_slam/laser_slam_tools/CATKIN_IGNORE

ENV MAKEFLAGS=-j3
# 1) third-party dependencies (gtsam, libpointmatcher, laser_slam, ...), cached separately.
RUN source /opt/ros/melodic/setup.bash \
    && catkin init && catkin config --extend /opt/ros/melodic --merge-devel \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status -j3 laser_slam_ros libpointmatcher_ros gtsam_catkin pcl_catkin \
        tf_graph_executor doxygen_catkin glog_catkin minkindr eigen_catkin
# 2) SegMatch packages. Logging-only patch of the (cloned, not upstream-tracked) laser_slam
#    back-end: print each loop closure's relative pose a_T_a_b so that run_demo.sh can check it
#    against the ground truth (the upstream log line only gives the two timestamps).
RUN sed -i 's|^\(\s*\)LOG(INFO) << "Creating loop closure factor.";|\1LOG(INFO) << "[replication] loop closure time_a_ns: " << loop_closure.time_a_ns << " time_b_ns: " << loop_closure.time_b_ns << " a_T_a_b: " << updated_loop_closure.T_a_b.getTransformationMatrix().format(Eigen::IOFormat(Eigen::FullPrecision, Eigen::DontAlignCols, " ", " "));\n&|' \
        src/laser_slam/laser_slam/src/incremental_estimator.cpp \
    && grep -n "replication" src/laser_slam/laser_slam/src/incremental_estimator.cpp
RUN source /opt/ros/melodic/setup.bash \
    && (catkin build --no-status -j3 segmapper \
        || (cat /catkin_ws/logs/segmatch/build.*.log | tail -n 80; exit 1)) \
    && ls /catkin_ws/devel/lib/segmapper/segmapper_node

COPY docker /segmap_docker
RUN chmod +x /segmap_docker/*.sh /segmap_docker/*.py
ENTRYPOINT ["/segmap_docker/entrypoint.sh"]
CMD ["/segmap_docker/run_demo.sh"]
