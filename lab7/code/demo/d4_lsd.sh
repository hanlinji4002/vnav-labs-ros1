#!/bin/bash
# 个人 D4（选做）：笔答题，终端打印要点并打开报告对应页
source $(dirname $0)/common.sh
title "个人 D4（选做）. Direct methods for SLAM（LSD-SLAM）"
echo "模块：Tracking 直接图像对齐（光度误差）| Depth map estimation 半稠密逆深度滤波 | Map optimization Sim(3) 位姿图 + 回环"
echo "相同：都是单目、关键帧、三线程、实时，回环都用 Sim(3) 位姿图修正尺度漂移"
echo "不同：ORB 用特征点 + 重投影误差；LSD 用像素亮度 + 光度误差，不提特征，地图是半稠密深度图"
echo "光照变化、遮挡：特征法更稳（ORB 只看亮度的大小顺序；被挡住的点匹配不上或被 RANSAC 剔除）"
page 6
