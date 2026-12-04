#!/bin/bash
# 个人 D3：笔答题，终端打印要点并打开报告对应页
source $(dirname $0)/common.sh
title "个人 D3. Feature-based methods for SLAM（ORB-SLAM）"
echo "模块：Tracking 每帧定位、决定关键帧 | Local Mapping 三角化新点、局部 BA | Loop Closing 找回环、修正漂移"
echo "      Place Recognition 词袋库 | Map 地图点/关键帧/共视图 | Map Initialization 单应/基础矩阵二选一"
echo "回环要过 4 关：词袋相似度够高 → 连续 3 个关键帧一致 → RANSAC 求 Sim(3) 内点够 → 引导搜索后再优化，内点仍够"
echo "错误回环：位姿图优化没有鲁棒核，会把整条轨迹拉弯，地图点被错误融合，而且撤销不了"
page 5
