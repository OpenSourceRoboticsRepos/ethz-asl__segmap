#!/usr/bin/env python
"""Rebuild the SegMap demo bag (2011_09_30_drive_18.bag, KITTI odometry seq. 05) from KITTI raw.

Reads the Velodyne scans and OXTS poses directly from 2011_09_30_drive_0018_sync.zip (may be the
sparse file written by fetch_kitti_drive18.sh, only those members need to be present) and the
calibration from 2011_09_30_calib.zip. Writes:
  * <out.bag>: /velodyne_points (sensor_msgs/PointCloud2, frame "velodyne", x y z intensity) and
    /tf (world -> velodyne, the OXTS GPS/INS pose, as in kitti2bag-style bags), as expected by
    segmapper/launch/kitti/kitti_loop_closure.yaml (odom_frame "world", sensor_frame "velodyne").
  * <out_gt.csv>: stamp_ns,x,y,z,R(row-major) of the velodyne pose in the world frame (ground truth for evaluation).

usage: kitti_raw_to_bag.py SYNC_ZIP CALIB_ZIP OUT_BAG OUT_GT_CSV [--every N] [--max N]
"""
import argparse
import datetime
import math
import zipfile

import numpy as np
import rospy
import rosbag
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage

DRIVE = '2011_09_30/2011_09_30_drive_0018_sync/'


def parse_stamp(line):
    date, time = line.strip().split(' ')
    hms, frac = time.split('.')
    dt = datetime.datetime.strptime(date + ' ' + hms, '%Y-%m-%d %H:%M:%S')
    epoch = (dt - datetime.datetime(1970, 1, 1)).total_seconds()
    return int(epoch) * 1000000000 + int((frac + '000000000')[:9])


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz.dot(ry).dot(rx)


def quat(r):
    # rotation matrix -> (x, y, z, w)
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    q[3] = (r[k, j] - r[j, k]) / s
    return tuple(q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sync_zip')
    ap.add_argument('calib_zip')
    ap.add_argument('out_bag')
    ap.add_argument('out_gt')
    ap.add_argument('--every', type=int, default=1)
    ap.add_argument('--max', type=int, default=0)
    a = ap.parse_args()

    cz = zipfile.ZipFile(a.calib_zip)
    calib = {}
    for line in cz.read('2011_09_30/calib_imu_to_velo.txt').decode().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            calib[k] = v
    t_velo_imu = np.eye(4)
    t_velo_imu[:3, :3] = np.array([float(x) for x in calib['R'].split()]).reshape(3, 3)
    t_velo_imu[:3, 3] = [float(x) for x in calib['T'].split()]
    t_imu_velo = np.linalg.inv(t_velo_imu)

    z = zipfile.ZipFile(a.sync_zip)
    stamps = [parse_stamp(l) for l in z.read(DRIVE + 'velodyne_points/timestamps.txt').decode().splitlines() if l.strip()]
    n = len(stamps)
    if a.max:
        n = min(n, a.max)
    er = 6378137.0
    scale = None
    t0_inv = None
    fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
              PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 12, PointField.FLOAT32, 1)]
    bag = rosbag.Bag(a.out_bag, 'w')
    gt = open(a.out_gt, 'w')
    gt.write('stamp_ns,x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22\n')
    written = 0
    for i in range(n):
        o = [float(x) for x in z.read(DRIVE + 'oxts/data/%010d.txt' % i).decode().split()]
        lat, lon, alt, roll, pitch, yaw = o[:6]
        if scale is None:
            scale = math.cos(lat * math.pi / 180.0)
        t = np.eye(4)
        t[:3, :3] = rot(roll, pitch, yaw)
        t[:3, 3] = [scale * lon * math.pi * er / 180.0,
                    scale * er * math.log(math.tan((90.0 + lat) * math.pi / 360.0)), alt]
        if t0_inv is None:
            t0_inv = np.linalg.inv(t)
        t_w_velo = t0_inv.dot(t).dot(t_imu_velo)
        stamp = rospy.Time(stamps[i] // 1000000000, stamps[i] % 1000000000)
        gt.write('%d,%.4f,%.4f,%.4f,' % (stamps[i], t_w_velo[0, 3], t_w_velo[1, 3], t_w_velo[2, 3])
                 + ','.join('%.7f' % v for v in t_w_velo[:3, :3].ravel()) + '\n')
        if i % a.every:
            continue
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'world'
        tf.child_frame_id = 'velodyne'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = t_w_velo[:3, 3]
        q = quat(t_w_velo[:3, :3])
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
        bag.write('/tf', TFMessage([tf]), stamp)

        raw = z.read(DRIVE + 'velodyne_points/data/%010d.bin' % i)
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = 'velodyne'
        msg.height = 1
        msg.width = len(raw) // 16
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = len(raw)
        msg.data = raw
        msg.is_dense = True
        bag.write('/velodyne_points', msg, stamp)
        written += 1
        if written % 200 == 0:
            print('[bag] %d / %d scans' % (written, n))
    bag.close()
    gt.close()
    print('[bag] wrote %d scans (%.1f s) to %s' % (written, (stamps[n - 1] - stamps[0]) * 1e-9, a.out_bag))


if __name__ == '__main__':
    main()
