#!/usr/bin/env python3
"""Warp depth of frame k into frame k+2 with the ground truth: is depth z or range along the ray?"""
import sys
import numpy as np
import rosbag
import rospy
from scipy.spatial.transform import Rotation, Slerp

bag = rosbag.Bag(sys.argv[1])
K = np.array([[415.69219381653056, 0, 360], [0, 415.69219381653056, 240], [0, 0, 1]])
T_cb = np.array([[0, 0, 1, 0], [-1, 0, 0, 0.05], [0, -1, 0, 0], [0, 0, 0, 1.]])
odom, depths = [], []
for topic, msg, t in bag.read_messages(topics=['/tesse/odom', '/tesse/depth_cam/mono/image_raw'], start_time=rospy.Time(60)):
    if topic == '/tesse/odom':
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        odom.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    elif len(depths) < 40:
        depths.append((msg.header.stamp.to_sec(), np.frombuffer(msg.data, np.float32).reshape(480, 720)))
    if len(depths) >= 40 and odom[-1][0] > depths[-1][0] + 0.1:
        break
o = np.array(odom)
slerp = Slerp(o[:, 0], Rotation.from_quat(o[:, 4:]))

def cam_pose(ts):
    T = np.eye(4)
    T[:3, :3] = slerp([ts]).as_dcm()[0]
    T[:3, 3] = [np.interp(ts, o[:, 0], o[:, i]) for i in (1, 2, 3)]
    return T @ T_cb

v, u = np.mgrid[20:460:8, 20:700:8]
rays = np.linalg.inv(K) @ np.vstack([u.ravel(), v.ravel(), np.ones(u.size)])
for mode in ('z-depth', 'range'):
    res = []
    for k in range(0, 36, 3):
        (t1, d1), (t2, d2) = depths[k], depths[k + 2]
        d = d1[v.ravel(), u.ravel()]
        P1 = rays * d if mode == 'z-depth' else rays / np.linalg.norm(rays, axis=0) * d
        T21 = np.linalg.inv(cam_pose(t2)) @ cam_pose(t1)
        P2 = T21[:3, :3] @ P1 + T21[:3, 3:4]
        uv = K @ P2
        x, y = uv[0] / uv[2], uv[1] / uv[2]
        ok = (x > 0) & (x < 719) & (y > 0) & (y < 479)
        meas = d2[y[ok].astype(int), x[ok].astype(int)]
        pred = P2[2, ok] if mode == 'z-depth' else np.linalg.norm(P2[:, ok], axis=0)
        res.append(np.median(np.abs(meas - pred)))
    print('%-8s median |depth residual| over 12 pairs: %.4f m' % (mode, np.median(res)))
print('depth frame dt %.3f s, motion per pair %.3f m' % (depths[2][0] - depths[0][0],
      np.linalg.norm(cam_pose(depths[2][0])[:3, 3] - cam_pose(depths[0][0])[:3, 3])))
