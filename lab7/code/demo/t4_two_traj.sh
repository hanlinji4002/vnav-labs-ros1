#!/bin/bash
# 4. 用 evo_traj 画两条轨迹（不对齐），弹窗 10 秒后关掉
source $(dirname $0)/common.sh
title "团队 4. 使用该工具绘制两条轨迹并分析差异（30 分）"
cd $T
echo "差异：形状相同，但两个系统各用自己的世界坐标系（ORB-SLAM3 以第一帧为原点，"
echo "Kimera 用真值初始化），所以不对齐时相差约 110.6° 的旋转；Kimera 只输出关键帧。"
echo
evo_show evo_traj tum kimera.txt orb_slam3.txt --plot --plot_mode xy
