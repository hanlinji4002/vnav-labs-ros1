#!/bin/bash
# D5：3D-3D 位姿估计（Arun 3 点法）。用法：D5.sh [ransac|noransac]，默认 ransac；整段约 4 分钟，Ctrl-C 提前结束
source ~/Desktop/LAB6/demo/common.sh
r=${1:-ransac}
case $r in ransac) use=true ;; noransac) use=false ;; *) echo "用法：D5.sh [ransac|noransac]"; exit 1 ;; esac
echo "== D5 Arun（$r）：深度图把匹配点变成 3D 点，平移有真实尺度（不再用真值缩放）"
echo "   RViz 里绿色箭头 = 真值，黄色 = 估计；匹配窗口绿色 = RANSAC 内点，红色 = 外点或没有深度"
echo "   约 4 分钟，播完自动结束"
run $OUT/D5_$r.log lab_6 video_tracking.launch pose_estimator:=3 use_ransac:=$use log_file:=$OUT/D5_$r.csv
python3 $L/demo/summary.py $OUT/D5_$r.csv
echo; echo "== 完整结果（results/stats.md）"; table "arun_$r"
