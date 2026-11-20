#!/usr/bin/env python3
"""Arun rotation error vs ground-truth rotation between the processed frames."""
import sys
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation, Slerp

o = []
for _, m, _ in rosbag.Bag(sys.argv[1]).read_messages(topics=['/tesse/odom']):
    q = m.pose.pose.orientation
    o.append([m.header.stamp.to_sec(), q.x, q.y, q.z, q.w])
o = np.array(o)
slerp = Slerp(o[:, 0], Rotation.from_quat(o[:, 1:]))
d = np.genfromtxt(sys.argv[2], delimiter=',', names=True)
t = d['stamp']
R = slerp(t)
rel = R[:-1].inv() * R[1:]
ang = np.degrees(np.linalg.norm(rel.as_rotvec(), axis=1))       # GT rotation between processed frames
dt = np.diff(t)
err = d['rot_deg'][1:]
rate = ang / dt
for lo, hi in [(0, 2), (2, 5), (5, 10), (10, 20), (20, 40), (40, 400)]:
    s = (rate >= lo) & (rate < hi)
    if s.sum():
        print('GT rotation rate %3d-%3d deg/s: %4d frames, median Arun rotation error %.3f deg, median GT rotation per frame %.2f deg'
              % (lo, hi, s.sum(), np.median(err[s]), np.median(ang[s])))
hi = err > 0.3
print('frames with error > 0.3 deg: %d; their median GT rotation per frame %.2f deg, error / GT rotation median %.2f'
      % (hi.sum(), np.median(ang[hi]), np.median(err[hi] / np.maximum(ang[hi], 1e-6))))
lo = err < 0.1
print('frames with error < 0.1 deg: %d; their median GT rotation per frame %.2f deg' % (lo.sum(), np.median(ang[lo])))
