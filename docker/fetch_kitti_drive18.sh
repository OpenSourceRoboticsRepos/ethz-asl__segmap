#!/bin/bash
# Download only the OXTS + Velodyne members of KITTI raw 2011_09_30_drive_0018_sync.zip (11.3 GB)
# into a sparse file of the same size (~5.5 GB actually written), plus the calibration zip.
# The images (bytes 1.6 MB .. 5.79 GB of the zip) are skipped with HTTP range requests.
# usage: fetch_kitti_drive18.sh <out_dir>
set -euo pipefail
OUT=${1:-/data}
mkdir -p "$OUT"
BASE=https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data
U=$BASE/2011_09_30_drive_0018/2011_09_30_drive_0018_sync.zip
Z=$OUT/2011_09_30_drive_0018_sync_sparse.zip
SIZE=11320688364
VELO_START=5792131851   # first local header of .../velodyne_points/ (stored, contiguous to EOF)
OXTS_END=1700000        # oxts/ members are the first ~1.6 MB of the zip
[ -f "$OUT/2011_09_30_calib.zip" ] || curl -fsSL -o "$OUT/2011_09_30_calib.zip" $BASE/2011_09_30_calib.zip
truncate -s $SIZE "$Z"
echo "[fetch] oxts range"
curl -fsSL -r 0-$OXTS_END "$U" | dd of="$Z" conv=notrunc bs=1M iflag=fullblock status=none
echo "[fetch] velodyne range (~5.5 GB) ..."
curl -fsSL --retry 5 -r $VELO_START- "$U" | dd of="$Z" seek=$VELO_START oflag=seek_bytes conv=notrunc iflag=fullblock bs=1M status=none
echo "[fetch] done: $Z"
