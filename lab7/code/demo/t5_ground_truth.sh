#!/bin/bash
# 5. 与真值比较：转换真值格式，SE(3) 对齐后算 APE，并弹出对齐后的轨迹图
source $(dirname $0)/common.sh
title "团队 5. 与真实姿态数据进行比较，同时考虑姿态对齐（30 分）"
cd $OUT; rm -f data.tum           # 已有 data.tum 时 evo 会停下来问要不要覆盖
evo evo_traj euroc $RH/vnav/data/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv --save_as_tum --no_warnings >/dev/null
cmp -s data.tum $T/data.tum && echo "真值已转成 TUM 格式 data.tum（和报告用的一致）"
cd $T
for f in kimera orb_slam3; do
  printf "%-10s APE RMSE  不对齐 %6.3f m   对齐后 %6.3f m\n" $f \
    $(evo evo_ape tum data.tum $f.txt | awk '/rmse/{print $2}') \
    $(evo evo_ape tum data.tum $f.txt -a | awk '/rmse/{print $2}')
done
echo "分析：不对齐时 ORB-SLAM3 的 6.3 m 只是坐标系不同造成的；对齐后 ORB-SLAM3 比 Kimera 准得多。"
echo "Kimera 是固定窗口平滑器、回环关闭，窗口外的旧状态不再修正，漂移一路累积。"
echo
evo_show evo_traj tum kimera.txt orb_slam3.txt --ref data.tum --align --plot --plot_mode xy
