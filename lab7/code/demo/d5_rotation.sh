#!/bin/bash
# 个人 D5（选做）：证明题，终端打印思路并打开报告对应页
source $(dirname $0)/common.sh
title "个人 D5（选做）. From landmark-based SLAM to rotation estimation"
echo "证明：范数对旋转不变，把 R_i 移进去后平移和路标在残差里都是线性的；"
echo "      固定旋转时就是线性最小二乘，闭式解 x* = A^+ B r，代回得 min_R r^T Q r，"
echo "      Q = B^T (I - A A^+) B + C^T C 只含旋转，证毕。"
echo "为什么可能更慢：Q 里有图拉普拉斯的逆，是稠密矩阵，每次迭代 O(N^3)，丢掉了原问题的稀疏性。"
page 6
