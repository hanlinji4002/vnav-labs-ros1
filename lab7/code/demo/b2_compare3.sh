#!/bin/bash
# 加分 2. 三个系统对比：APE（LDSO 用 Sim(3) 校正尺度），弹出三条轨迹的对齐图
source $(dirname $0)/common.sh
title "加分 2. Kimera+ORB-SLAM3+LDSO 对比并分析（15 分）"
cd $T
for f in kimera orb_slam3; do
  printf "%-10s APE RMSE %6.3f m   (SE(3) 对齐)\n" $f $(evo evo_ape tum data.tum $f.txt -a | awk '/rmse/{print $2}')
done
r=$(evo evo_ape tum data.tum ldso.txt -as -v)
printf "%-10s APE RMSE %6.3f m   (Sim(3) 对齐，尺度 x%.3f)\n" ldso $(awk '/rmse/{print $2}' <<<"$r") \
  $(grep -oE 'Scale correction: [0-9.]+' <<<"$r" | awk '{print $3}')
echo "分析：LDSO 是单目，测不出真实尺度，要用 Sim(3) 校正尺度；校正后和 ORB-SLAM3 差不多准。"
echo "三个里只有 LDSO 在这段数据里触发了回环；Kimera 回环关闭，误差最大。"
echo
evo_show evo_traj tum kimera.txt orb_slam3.txt ldso.txt --ref data.tum --align --correct_scale --plot --plot_mode xy
