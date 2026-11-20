#!/bin/bash
# D2：已知旋转的 2 点最小解 + RANSAC（个人题）：答案 + 数值验证
L=~/Desktop/LAB6
cat $L/deliverable12answer/deliverable2.txt
echo; echo "== 数值验证：随机问题上的 2 点解、深度公式、50 % 外点下的 RANSAC"
python3 $L/scripts/verify_math.py | grep "^D2"
