#!/usr/bin/env python3
"""Print camera info, image formats, stamps and depth range of the first frames."""
import sys
import numpy as np
import rosbag

bag = rosbag.Bag(sys.argv[1])
seen = {}
odom = []
for topic, msg, t in bag.read_messages(start_time=None):
    if topic == '/tesse/odom':
        if len(odom) < 400:
            odom.append((msg.header.stamp.to_sec(), msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z))
        continue
    seen[topic] = seen.get(topic, 0) + 1
    if seen[topic] > 3:
        if all(v > 3 for v in seen.values()) and len(seen) == 5 and len(odom) >= 400:
            break
        continue
    if topic.endswith('camera_info'):
        print(topic, 'stamp %.4f bag %.4f' % (msg.header.stamp.to_sec(), t.to_sec()), msg.width, msg.height, 'K', list(msg.K), 'D', list(msg.D), msg.distortion_model, msg.header.frame_id)
    elif topic.endswith('image_raw'):
        print(topic, 'stamp %.4f bag %.4f' % (msg.header.stamp.to_sec(), t.to_sec()), msg.width, msg.height, msg.encoding, msg.step, msg.header.frame_id)
        if 'depth' in topic and seen[topic] == 1:
            dt = np.float32 if msg.encoding == '32FC1' else np.uint16
            d = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.width)
            f = d[np.isfinite(d)]
            print('   depth min %.3f median %.3f max %.3f, finite %.1f%%' % (f.min(), np.median(f), f.max(), 100.0 * f.size / d.size))
    elif topic == '/clock':
        print(topic, msg.clock.to_sec())
o = np.array(odom)
print('odom first stamps', o[:3, 0], 'rate %.1f Hz' % (1 / np.median(np.diff(o[:, 0]))))
print('odom pos first', o[0, 1:], 'after 2 s', o[-1, 1:])
