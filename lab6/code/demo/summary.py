#!/usr/bin/env python3
"""Summary of one demo run: python3 summary.py <csv>"""
import sys
import numpy as np

d = np.genfromtxt(sys.argv[1], delimiter=',', names=True)
if d.size < 2:
    sys.exit('too few frames in ' + sys.argv[1])
tu = d['tran_unit'][np.isfinite(d['tran_unit'])]
print('== 本次运行：%d 帧，内点率中位数 %.2f' % (len(d), np.median(d['inliers'] / np.maximum(d['matches'], 1))))
print('   旋转误差中位数 %.3f deg（< 1 deg %.0f %%，< 0.1 deg %.0f %%）' % (
    np.median(d['rot_deg']), 100 * np.mean(d['rot_deg'] < 1), 100 * np.mean(d['rot_deg'] < 0.1)))
print('   平移误差中位数 %.3f（单位向量，< 0.5 %.0f %%，< 0.1 %.0f %%），%.4f m' % (
    np.median(tu), 100 * np.mean(tu < 0.5), 100 * np.mean(tu < 0.1), np.median(d['tran_m'])))
