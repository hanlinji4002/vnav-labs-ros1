#!/bin/bash
# 四种方法 x（RANSAC / 无 RANSAC），再加 4 组 RANSAC 不在内点上重拟合的对照（refine:=false），然后画图；约 50 分钟
cd ~/Desktop/LAB6/scripts
rate=${1:-1.0}
./run_method.sh 5pt_ransac 0 true $rate
./run_method.sh 8pt_ransac 1 true $rate
./run_method.sh 2pt_ransac 2 true $rate
./run_method.sh arun_ransac 3 true $rate
./run_method.sh 5pt_noransac 0 false $rate
./run_method.sh 8pt_noransac 1 false $rate
./run_method.sh 2pt_noransac 2 false $rate
./run_method.sh arun_noransac 3 false $rate
for m in "5pt 0" "8pt 1" "2pt 2" "arun 3"; do
  set -- $m
  ./run_method.sh minimal_sample/$1_ransac $2 true $rate refine:=false
done
python3 plot_rpe.py
