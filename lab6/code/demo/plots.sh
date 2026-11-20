#!/bin/bash
# 交付的 RPE 图（报告里的图）+ 统计表（之前完整跑出的结果）；关掉图片窗口即可
L=~/Desktop/LAB6
export DISPLAY=${DISPLAY:-:0}
cat $L/results/stats.md
eog $L/results/figures/fig_*.png > /dev/null 2>&1 &
