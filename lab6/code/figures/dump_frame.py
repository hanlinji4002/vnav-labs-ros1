#!/usr/bin/env python3
"""Save the RGB and depth image of one frame of the bag as npz (for fig_dataset in make_figures.py).

Usage (on the guest): dump_frame.py <office_ros1.bag> <out.npz> [bag time in s]
"""
import sys
import numpy as np
import rosbag
import rospy

t = float(sys.argv[3]) if len(sys.argv) > 3 else 84.0
img = {}
for topic, msg, _ in rosbag.Bag(sys.argv[1]).read_messages(
        topics=['/tesse/left_cam/rgb/image_raw', '/tesse/depth_cam/mono/image_raw'], start_time=rospy.Time(t)):
    if topic.endswith('rgb/image_raw') and 'rgb' not in img:
        img['rgb'] = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        img['t'] = msg.header.stamp.to_sec()
    elif topic.endswith('mono/image_raw') and 'depth' not in img:
        img['depth'] = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    if len(img) == 3:
        break
np.savez_compressed(sys.argv[2], **img)
print('saved', sys.argv[2], 't = %.3f' % img['t'])
