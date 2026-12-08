#!/bin/bash
# SegMatch online loop-closure demo on KITTI odometry sequence 05 (raw drive 2011_09_30_0018),
# the experiment of Sec. IV-E of the ICRA 2017 paper (12 true / 0 false loop closures).
set -uo pipefail
DATA=${DATA:-/data}
BAG=${BAG:-$DATA/2011_09_30_drive_18.bag}
GT=${GT:-$DATA/2011_09_30_drive_18_gt.csv}
PLAY_RATE=${PLAY_RATE:-1.0}
SETTLE_S=${SETTLE_S:-30}
PASS_MIN_TP=${PASS_MIN_TP:-12}
OUT=$DATA/out; mkdir -p "$OUT"

if [ ! -f "$BAG" ] || [ ! -f "$GT" ] || ! head -1 "$GT" | grep -q r22; then
  Z=$DATA/2011_09_30_drive_0018_sync_sparse.zip
  if [ ! -f "$Z" ] || [ ! -f "$DATA/2011_09_30_calib.zip" ] || [ ! -f "$DATA/.fetch_done" ]; then
    /segmap_docker/fetch_kitti_drive18.sh "$DATA" && touch "$DATA/.fetch_done" || { echo "[demo] RESULT: FAIL (download)"; exit 1; }
  fi
  echo "[demo] building $BAG from KITTI raw"
  python /segmap_docker/kitti_raw_to_bag.py "$Z" "$DATA/2011_09_30_calib.zip" "$BAG.tmp" "$GT" \
    && mv "$BAG.tmp" "$BAG" || { echo "[demo] RESULT: FAIL (bag conversion)"; exit 1; }
fi

echo "[demo] host: $(nproc) cpus visible; uptime: $(cat /proc/loadavg)"
roscore -p "$ROS_MASTER_PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done
roslaunch --wait /segmap_docker/segmatch_kitti_headless.launch bag_file:="$BAG" > "$OUT/segmapper.log" 2>&1 &
LAUNCH=$!
sleep 8
kill -0 $LAUNCH 2>/dev/null || { tail -n 20 "$OUT/segmapper.log"; echo "[demo] RESULT: FAIL (segmapper did not start)"; exit 1; }
T0=$(date +%s)
echo "[demo] playing $BAG at rate $PLAY_RATE"
rosbag play -q -r "$PLAY_RATE" --clock -d 2 "$BAG" > "$OUT/rosbag_play.log" 2>&1
T1=$(date +%s)
echo "[demo] bag finished after $((T1-T0)) s wall; waiting ${SETTLE_S} s for SegMatch to drain"
sleep "$SETTLE_S"
echo "[demo] load during run: $(cat /proc/loadavg)"
kill -INT $LAUNCH; wait $LAUNCH
kill -INT $CORE; wait $CORE 2>/dev/null

echo "[demo] $(grep -c "Found loop closure" "$OUT/segmapper.log") loop closures reported by segmapper"
python /segmap_docker/eval_loop_closures.py "$OUT/segmapper.log" "$GT" "$PASS_MIN_TP"
