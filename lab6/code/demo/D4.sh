#!/bin/bash
# D4：2D-2D 位姿估计。用法：D4.sh [5pt|8pt|2pt] [ransac|noransac]，默认 5pt ransac；整段约 4 分钟，Ctrl-C 提前结束
source ~/Desktop/LAB6/demo/common.sh
m=${1:-5pt}; r=${2:-ransac}
case $m in 5pt) est=0 ;; 8pt) est=1 ;; 2pt) est=2 ;; *) echo "用法：D4.sh [5pt|8pt|2pt] [ransac|noransac]"; exit 1 ;; esac
case $r in ransac) use=true ;; noransac) use=false ;; *) echo "用法：D4.sh [5pt|8pt|2pt] [ransac|noransac]"; exit 1 ;; esac
echo "== D4 $m（$r）：RViz 里绿色箭头 = 真值相机位姿，黄色 = 上一帧真值 + 本帧估计的相对位姿（平移按真值缩放）"
echo "   匹配窗口：线段 = 上一帧到本帧的位置，绿色 = 本方法用到的匹配（RANSAC 内点），红色 = 剔除的外点"
echo "   约 4 分钟，播完自动结束"
run $OUT/D4_${m}_$r.log lab_6 video_tracking.launch pose_estimator:=$est use_ransac:=$use log_file:=$OUT/D4_${m}_$r.csv
python3 $L/demo/summary.py $OUT/D4_${m}_$r.csv
echo; echo "== 完整结果（results/stats.md）"; table "${m}_$r"
