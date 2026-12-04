#!/bin/bash
# 2. 运行 Kimera：容器里跑实验的 run_kimera.sh（MH_01_easy，双目+IMU，回环关闭），10 秒后关掉
source $(dirname $0)/common.sh
title "团队 2. 运行 Kimera（20 分）  MH_01_easy，双目 + IMU"
dock kimera
move_when_up feature_tracks -1 -1 &      # 特征窗口挪到右下角，露出 3D 轨迹窗口
follow kimera 'Parsing|Running dataset|Spinning'
n=$(($(wc -l < $OUT/kimera/traj_vio.csv 2>/dev/null || echo 1) - 1))
echo "这几秒 Kimera 输出了 $n 个关键帧位姿（完整跑完是 811 个）"
