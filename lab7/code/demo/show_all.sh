#!/bin/bash
# 依次演示团队部分和加分题（每个 10 秒以内）；个人 D1–D5 是笔答题，脚本单独运行，不在这里
cd $(dirname $0)
for s in t1_docker t2_kimera t2b_orbslam t3_timestamps t4_two_traj t5_ground_truth b1_ldso b2_compare3; do
  ./$s.sh || exit
done
