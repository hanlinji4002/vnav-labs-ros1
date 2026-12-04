#!/bin/bash
# 个人 D1：用报告的 fig_spy.py 现场读讲义的 spy 图、算边缘化，弹窗显示
source $(dirname $0)/common.sh
title "个人 D1. Spy Game（信息矩阵的稀疏结构与边缘化）"
cd $OUT && MPLCONFIGDIR=$RH/.cache/matplotlib timeout --foreground $(left) $L/evo_env/bin/python $(dirname $0)/d1_spy.py $(echo "$(left) - 3" | bc)
true
