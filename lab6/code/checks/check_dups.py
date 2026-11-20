#!/usr/bin/env python3
"""Are consecutive RGB images of the bag identical? Print counts and the stamp gaps around them."""
import sys
import numpy as np
import rosbag

prev, prev_t = None, None
n = same = 0
gaps_same, gaps_diff, runs = [], [], []
first = []
for _, m, _ in rosbag.Bag(sys.argv[1]).read_messages(topics=['/tesse/left_cam/rgb/image_raw']):
    img = np.frombuffer(m.data, np.uint8)
    t = m.header.stamp.to_sec()
    if prev is not None:
        d = np.abs(img[::7].astype(np.int16) - prev[::7]).mean()
        if d == 0:
            same += 1
            gaps_same.append(t - prev_t)
            if len(first) < 8:
                first.append(round(t - 24.0, 3))
        else:
            gaps_diff.append(t - prev_t)
    prev, prev_t = img, t
    n += 1
print('images %d, identical to the previous one: %d (%.1f %%)' % (n, same, 100.0 * same / max(n - 1, 1)))
print('stamp gap: identical pairs median %.3f s, different pairs median %.3f s' % (
    np.median(gaps_same) if gaps_same else float('nan'), np.median(gaps_diff)))
print('gap histogram (different pairs):', np.unique(np.round(gaps_diff, 2), return_counts=True))
print('first identical frames at t =', first)
