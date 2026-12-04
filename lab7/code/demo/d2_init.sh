#!/bin/bash
# 个人 D2：笔答题，终端打印要点并打开报告对应页
source $(dirname $0)/common.sh
title "个人 D2. Well-begun is Half Done（位姿图优化的初值）"
echo "做法：固定第一个位姿为单位阵，在整个位姿图上（里程计边 + 回环边）用 BFS 建一棵以它为根的生成树，"
echo "      每个位姿的初值 = 沿树上的路径把相对测量依次连乘。"
echo "理由：BFS 到每个位姿走的边最少，串起来的带噪测量最少，误差累积最小；"
echo "      回环旁边的位姿直接经回环边得到，不用绕整圈里程计（g2o 的 spanning-tree 初始化）。"
page 4
