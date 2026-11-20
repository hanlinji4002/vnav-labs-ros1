#!/bin/bash
# D3：Initial Setup：相机内参/畸变（bag 里的 camera_info 与代码一致），关键点先 calibrateKeypoints 再进 RANSAC
source ~/Desktop/LAB6/demo/common.sh
S=$L/vnav_ws/src/lab_6/src/pose_estimation.cpp
echo "== bag 里的 /tesse/left_cam/camera_info（第一条）"
python3 - $BAG <<'PY'
import sys, rosbag
for _, m, _ in rosbag.Bag(sys.argv[1]).read_messages(topics=['/tesse/left_cam/camera_info']):
    print('   %dx%d  K = %s  D = %s (%s)' % (m.width, m.height, list(m.K), list(m.D), m.distortion_model))
    break
PY
echo "== 代码里的内参和畸变（main）"
sed -n '/^int main/,/^}/p' $S | grep "camera_params_\.\(K\|D\)" | sed 's/^ */   /'
echo "== calibrateKeypoints：去畸变后转成单位方向向量（焦距归一化为 1）"
sed -n '/^void calibrateKeypoints/,/^}/p' $S | grep -vE "^\s*//|^\s*$" | sed 's/^/   /'
echo "== cameraCallback 里在 RANSAC 之前调用"
grep -n "calibrateKeypoints(pts1" $S | sed 's/^/   /'
