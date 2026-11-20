#!/bin/bash
# D1：Nister 5 点法（个人题）：答案 + 数值验证（RANSAC 迭代次数）
L=~/Desktop/LAB6
cat $L/deliverable12answer/deliverable1.txt
echo; echo "== 数值验证：期望迭代次数 1/(1-eps)^s 与仿真，99 % 置信度的次数"
python3 $L/scripts/verify_math.py | grep "^D1"
