#!/bin/bash
# 2b. 运行 ORB-SLAM3：容器里跑实验的 run_orbslam.sh（双目+IMU，实时回放），10 秒后关掉
source $(dirname $0)/common.sh
title "团队 2b. 运行 ORB-SLAM3（PDF 未单列；第 3、4 项要用它的轨迹）"
dock orbslam
move_when_up 'ORB-SLAM3: Current Frame' -1 27 &     # 当前帧窗口挪到右上角，露出地图
follow orbslam 'LOADED|Vocabulary loaded|New Map|Not enough motion|VIBA'
