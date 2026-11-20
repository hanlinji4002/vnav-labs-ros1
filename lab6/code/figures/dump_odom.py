#!/usr/bin/env python3
"""Save the odometry of the bag (time, position, quaternion xyzw) as npz for make_figures.py.

Usage (on the guest): dump_odom.py <office_ros1.bag> <out.npz>
"""
import sys
import numpy as np
import rosbag

o = []
for _, m, _ in rosbag.Bag(sys.argv[1]).read_messages(topics=['/tesse/odom']):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    o.append([m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
np.savez_compressed(sys.argv[2], odom=np.array(o))
print('saved', sys.argv[2], len(o), 'poses')
