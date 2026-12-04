#!/bin/bash
# 3. 修复时间戳：在原始输出的副本上运行实验的 fix_timestamps.py
source $(dirname $0)/common.sh
title "团队 3. 修复 ORB-SLAM3 轨迹文件上的时间戳（10 分）"
D=$OUT/fix; rm -rf $D; mkdir -p $D/output/orbslam $D/output/kimera
cp $L/lab9/output/orbslam/CameraTrajectory.txt $D/output/orbslam/
cp $L/lab9/output/kimera/traj_vio.csv $D/output/kimera/
cd $D && $L/evo_env/bin/python $L/lab9/fix_timestamps.py || exit 1
r() { awk '{printf "%s", $1; for(i=2;i<=8;i++) printf " %.3f", $i; print ""}' $1 | head -1; }      # 原样的时间
s() { awk '{printf "%.6f", $1; for(i=2;i<=8;i++) printf " %.3f", $i; print ""}' $1 | head -1; }    # 秒
echo "ORB-SLAM3 修复前（t x y z qx qy qz qw，时间是纳秒）："; r output/orbslam/CameraTrajectory.txt
echo "ORB-SLAM3 修复后（时间是秒）：";                        s output/orbslam/orb_slam3.txt
echo
echo "Kimera 修复前（EuRoC CSV：纳秒，t x y z qw qx qy qz）："
sed -n 2p output/kimera/traj_vio.csv | awk -F, '{printf "%s", $1; for(i=2;i<=8;i++) printf ",%.3f", $i; print ",..."}'
echo "Kimera 修复后（TUM：秒，t x y z qx qy qz qw）：";        s output/kimera/kimera.txt
echo
cmp -s output/orbslam/orb_slam3.txt $T/orb_slam3.txt && cmp -s output/kimera/kimera.txt $T/kimera.txt \
  && echo "结果和报告里用的 orb_slam3.txt、kimera.txt 完全一致"
