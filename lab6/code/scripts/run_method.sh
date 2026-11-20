#!/bin/bash
# 无界面跑一种方法：scripts/run_method.sh <名字> <0:5pt|1:8pt|2:2pt|3:Arun> <true|false RANSAC> [播放倍率] [其他 launch 参数...]
source ~/Desktop/LAB6/scripts/common.sh
name=$1; est=$2; ransac=$3; rate=${4:-1.0}
shift 4 2>/dev/null || shift $#
mkdir -p $(dirname $G/$name)
roslaunch lab_6 video_tracking.launch pose_estimator:=$est use_ransac:=$ransac rate:=$rate \
  rviz:=false show_matches:=false log_file:=$G/$name.csv "$@" > $G/$name.log 2>&1
echo "== $name: $(($(wc -l < $G/$name.csv) - 1)) frames"
